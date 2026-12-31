"""Fault injection on the original production 416 MuJoCo pickup trajectories.

All samples refer to positions at the start of an integration step. Forces
are the ones solved at that position during the step. No live interfaces.
"""
from collections import defaultdict
from dataclasses import asdict
from hashlib import sha256
import csv
import json
import numpy as np
import mujoco as mj

from scene import doc, write, check, digest, BANK, G
from screen import controls_for, xml, g, block, cyl, trial, with_mass, recipe, audit

DT, CUT, END = .001, 3550, 4550
STATE = mj.mjtState.mjSTATE_INTEGRATION


def sha(a):
    return sha256(np.asarray(a).tobytes()).hexdigest()


def build(scene, spec, row):
    rig, tr = scene.rig, trial(spec)
    g.check(rig, tr)
    check(json.loads(json.dumps(asdict(spec))) == row["spec"], "grasp changed")
    kw = dict(mu=.25, cad=scene.cad)
    if tr.shape == "box":
        axis = np.asarray(spec.oblique.approach_axis_world)
        tree = block.build_oblique_scene(rig, scene.inertials, spec.oblique,
                                         world_offset_mm=(0.,0.,0.), **kw)
    else:
        tree, axis = cyl.build_cyl_scene(rig, scene.inertials, spec, off_kw=None, **kw)
    source = xml(tree)
    m = mj.MjModel.from_xml_string(source)
    tree.find("worldbody/body[@name='object']/geom").set("mass","variable")
    check(sha256(xml(tree).encode()).hexdigest()==row["shape_sha256"],"scene differs from pickup")
    u = controls_for(spec, np.arange(END)*DT, axis)
    check(sha(u)==row["controls_sha256"] and np.all(u[2550:]==u[CUT]), "command drift")
    check((g.RAISE,g.HOLD,g.END)==(1.8,2.55,4.55) and m.opt.timestep==DT,"time")
    check(m.nu==23 and m.na==0 and not m.opt.disableactuator and
          np.array_equal(m.actuator_group,[0]*20+[1]*3), "hand and stage actuator groups")
    ids = np.array([m.joint(j).id for j in rig.sk.JOINTS])
    qi, vi = m.jnt_qposadr[ids], m.jnt_dofadr[ids]
    check(np.array_equal(m.actuator_trnid[:20,0],ids) and
          np.all(m.actuator_forcerange[:20]==[-.21,.21]) and
          np.all(m.actuator_gainprm[:20,0]==4) and
          np.all(m.actuator_biasprm[:20,1:3]==[-4,-.085]), "servo mapping")
    check(np.all(m.dof_armature[vi]==.00025) and np.all(m.dof_damping[vi]==.006)
          and np.all(m.dof_frictionloss[vi]==.004) and not np.any(m.jnt_stiffness[ids]),
          "passive hand parameters")
    check(not m.neq and not m.nexclude and np.array_equal(m.opt.gravity,[0.,0.,-9.81])
          and m.joint("object").type[0]==mj.mjtJoint.mjJNT_FREE and
          np.isclose(m.body("object").mass[0]*1000,tr.mass_g) and
          m.geom("object").friction[0]==.25 and m.geom("table").friction[0]==.65,
          "object, gravity, or friction")
    return m, u, qi, vi, sha256(source.encode()).hexdigest()


def pack(m, d):
    state = np.empty(mj.mj_stateSize(m, STATE))
    mj.mj_getState(m, d, state, STATE)
    return state


def restore(m, state):
    d = mj.MjData(m)
    mj.mj_setState(m, d, state, STATE)
    check(sha(pack(m,d))==sha(state), "initial state differs")
    return d


class Observe:
    def __init__(self, scene, m, tr, qi, vi):
        self.m, self.tr, self.rig, self.qi, self.vi = m, tr, scene.rig, qi, vi
        self.palm, self.obj = m.body("palm").id, m.body("object").id
        self.go, self.table = m.geom("object").id, m.geom("table").id
        self.peer = "index" if tr.shape=="box" else "middle"
        self.sites = [m.site(x+"_tip").id for x in ("thumb",self.peer)]
        self.digits = (*self.rig.sk.DIGITS,"palm")
        self.parts, self.groups = {}, {}
        self.mats = {r["name"]:r["material"] for r in scene.data["parts"]}
        for i in range(m.ngeom):
            if i in (self.go, self.table):
                continue
            name = m.geom(i).name
            self.parts[i] = audit.part_of(name) if name.startswith("cad_") else name
            self.groups[i] = self.digits.index(m.body(m.geom_bodyid[i]).name.split("_")[0])
        for t in (self.go,self.table):
            visible = [i for i in self.parts if (m.geom_contype[t] & m.geom_conaffinity[i])
                          or (m.geom_contype[i] & m.geom_conaffinity[t])]
            check(len(visible)==851 and len({self.parts[i] for i in visible})==361 and
                  all(m.geom(i).name.startswith("cad_") for i in visible),"geometry coverage")

    def step(self, d, u, last=False):
        m = self.m
        d.ctrl[:] = u
        q, v = d.qpos[self.qi], d.qvel[self.vi]
        if last:
            mj.mj_forward(m,d)
        else:
            mj.mj_step(m,d)
        check(not np.any(d.warning.number) and not np.any(d.qfrc_applied)
              and not np.any(d.xfrc_applied),"external effort or solver warning")
        check(np.max(abs(d.qfrc_passive[self.vi]+.006*v)) < 1.e-12,"unexpected joint spring or damping")
        wrist, center = d.xpos[self.palm].copy(), d.xpos[self.obj].copy()
        rotation = d.xquat[self.obj].copy()
        normal, force = np.zeros(6), np.zeros(6)
        support = up = depth = 0.
        touches = defaultdict(float)
        unexpected = []
        table_contact = False
        for k,c in enumerate(d.contact):
            a,b = c.geom1,c.geom2
            if self.go not in (a,b):
                pair = [m.geom(x).name if x==self.table else self.parts[x] for x in (a,b)]
                unexpected.append("hand/table or self "+" ".join(pair))
                continue
            other = b if a==self.go else a
            mj.mj_contactForce(m,d,k,force)
            if other==self.table:
                table_contact = True
                support += force[0]
                continue
            check(c.friction[0]==.25,"contact coefficient")
            normal[self.groups[other]] += force[0]
            depth = max(depth,-c.dist)
            up += (1. if b==self.go else -1.) * (c.frame.reshape(3,3)[:,2] @ force[:3])
            if force[0]>1e-4:
                touches[self.parts[other]] += force[0]
        for part,f in touches.items():
            role = cyl.classify_cylinder_contact_role(part,self.mats.get(part,""))
            if role=="unacceptable_contact" or (self.tr.shape=="box" and role!="soft_elastomer_pad"):
                unexpected.append("forbidden "+part)
            if role=="soft_elastomer_pad" and f>(2. if "little" in part else 5.):
                unexpected.append("pad load "+part)
        return dict(q=q,speed=v,wrist=wrist,center=center,rotation=rotation,
                    torque=d.actuator_force[:20].copy(),normal=normal,supported=support,
                    hand_up=up,object_depth=depth,table_contact=table_contact,parts=dict(touches),
                    issues=unexpected,tips=d.site_xpos[self.sites].copy(),
                    hand_generalized_Nm=float(max(abs(d.qfrc_actuator[self.vi]))),
                    stage_N=float(np.linalg.norm(d.actuator_force[20:])),
                    passive_viscous_Nm=float(max(abs(d.qfrc_passive[self.vi]))))

    def describe(self, x, base, lift, ms):
        q = np.rad2deg(x["q"])
        pose = self.rig.named(q)
        flags = x["issues"] + list(self.rig.sk.motion_warnings(pose)) + list(G.plate_warnings(pose))
        lim = np.rad2deg(self.rig.limits)
        reserve = np.minimum(q-lim[:,0],lim[:,1]-q)
        j = int(reserve.argmin())
        if reserve[j]<0:
            flags.append("joint range "+self.rig.sk.JOINTS[j])
        if pose["thumb_cmc"]>60:
            flags.append("CMC above 60 deg")
        rpm = abs(x["speed"])*30/np.pi
        if max(rpm)>150:
            flags.append("speed "+self.rig.sk.JOINTS[int(rpm.argmax())])
        if x["object_depth"]>=.001:
            flags.append("overlap at least 1 mm")
        if max(abs(x["torque"]))>=.21-1e-8:
            flags.append("active torque cap")
        moved = 1000*(x["center"]-base["center"])
        shift = moved - 1000*(x["tips"]-base["tips"])
        palm = x["center"]-x["wrist"]
        relative = lambda start: np.linalg.norm(palm - (start["center"]-start["wrist"]))*1000
        up = np.empty(3)
        mj.mju_rotVecQuat(up,np.array([0.,0.,1.]),x["rotation"]*[1,-1,-1,-1])
        a,b = self.tr.size_mm[0], self.tr.size_mm[-1]
        extent = (np.abs(up)@self.tr.size_mm if self.tr.shape=="box"
                  else a*np.linalg.norm(up[:2])+b*abs(up[2]))
        squeeze = x["normal"]
        paired = squeeze[4]>.02 and (squeeze[0]>.02 if self.tr.shape=="box"
                                      else sum(squeeze[:4]>.02)>=2)
        dot = abs(x["rotation"] @ base["rotation"])
        return dict(ms=ms,normal_N=sum(squeeze),hand_up_N=x["hand_up"],
            opposed=bool(paired),support_N=x["supported"],table_touch=x["table_contact"],
            table_gap_mm=x["center"][2]*1000-extent,dz_mm=moved[2],
            center_motion_mm=np.linalg.norm(moved),palm_relative_mm=relative(base),
            slip_since_lift_mm=relative(lift),turn_deg=np.rad2deg(2*np.arccos(min(1.,dot))),
            thumb_relative_mm=np.linalg.norm(shift[0]),peer_relative_mm=np.linalg.norm(shift[1]),
            tips_relative_mm=np.linalg.norm(shift.mean(axis=0)),tips_relative_dz_mm=shift[:,2].mean(),
            opening_mm=np.linalg.norm(x["tips"][0]-x["tips"][1])*1000,
            wrist_motion_mm=np.linalg.norm(x["wrist"]-base["wrist"])*1000,
            active_Nm=max(abs(x["torque"])),generalized_Nm=x["hand_generalized_Nm"],
            passive_viscous_Nm=x["passive_viscous_Nm"],stage_N=x["stage_N"],
            min_reserve_deg=reserve[j],nearest_joint=self.rig.sk.JOINTS[j],angle_deg=q[j],
            thumb_cmc_deg=pose["thumb_cmc"],peak_rpm=max(rpm),
            peak_joint_change_deg=max(abs(q-np.rad2deg(base["q"]))),
            issues=flags,parts=x["parts"])


def concise(row):
    return {k:(round(float(v),8) if isinstance(v,(np.floating,float)) else
        {p:round(float(f),7) for p,f in v.items()} if isinstance(v,dict) else v)
        for k,v in row.items()}


def summarize(rows):
    valid = [r for r in rows if not r["issues"]]
    check(valid and len(valid)>=len(rows)-1, "state outside interpretation window")
    def first(fn):
        return next((r["ms"] for r in valid if fn(r)),None)
    return dict(valid_until_ms=valid[-1]["ms"], sample_count=len(valid),
        first_bound=concise(rows[-1]) if rows[-1]["issues"] else None,
        first_unopposed_ms=first(lambda r:not r["opposed"]),
        first_under_002_N_ms=first(lambda r:r["normal_N"]<.02),
        first_5mm_slip_since_lift_ms=first(lambda r:r["slip_since_lift_mm"]>=5.),
        first_table_contact_ms=first(lambda r:r["table_touch"]),
        first_support_above_002_N_ms=first(lambda r:r["support_N"]>.02),
        first_new_part_ms=first(lambda r:set(r["parts"])-set(rows[0]["parts"])),
        new_parts=sorted(set().union(*(r["parts"] for r in valid))-set(rows[0]["parts"])),
        active_peak_Nm=max(r["active_Nm"] for r in valid),
        generalized_peak_Nm=max(r["generalized_Nm"] for r in valid),
        motion_max_mm=max(r["center_motion_mm"] for r in valid),
        max_relative_to_tip_midpoint_mm=max(r["tips_relative_mm"] for r in valid),
        min_clearance_mm=min(r["table_gap_mm"] for r in valid),
        min_stage_force_N=min(r["stage_N"] for r in valid),
        first=concise(rows[0]), last=concise(valid[-1]))


def run(scene, name, mass, proof, save):
    key = f"{name}_{mass}_nominal"
    print("Replay",key,flush=True)
    original = proof/"screen"/(key+".json")
    source = doc(original)
    trace = proof/"traces"/(key+".npz")
    profile = doc(proof/"profile_trace"/"screen"/(key+".json"))
    check(source["dynamics_candidate"] and source["score"]["retained"] and
          source["manifest_sha256"]==scene.meta["manifest_sha256"] and
          source["wire_stamp"]==BANK and source["actual_contact_mu"]==[.25] and
          profile["trace_sha256"]==digest(trace) and profile["input_sha256"]==digest(original)
          and profile["warning_states"]==0 and profile["states"]==4551, "unverified initial trace")
    with np.load(trace) as npz:
        truth = dict(npz)
    spec = with_mass(recipe(name),mass)
    tr = trial(spec)
    m,u,qi,vi,xmlhash = build(scene,spec,source)
    check(np.array_equal(truth["controls"],u) and np.array_equal(truth["t"],np.arange(END)*DT),
          "original command or time changed")
    see = Observe(scene,m,tr,qi,vi)
    d = mj.MjData(m)
    d.qpos[qi] = u[0,:20]
    mj.mj_forward(m,d)
    rows, prior = [], []
    fields = ("q","speed","wrist","center","rotation","torque","normal","supported","hand_up","object_depth")
    for i in range(END):
        if i==CUT:
            state = pack(m,d)
            check(abs(d.time-CUT*DT)<1e-9,"fork time")
            d = restore(m,state)
        x = see.step(d,u[i])
        for k in fields:
            check(np.array_equal(x[k],truth[k][i]),f"{key} differs from saved {k} at {i}")
        check(not x["issues"],"original contact failure")
        if i==199:
            supported = dict(time_s=i*DT,table_N=x["supported"],normal_N=sum(x["normal"]))
        if i==1800:
            lift = x
        if i==CUT-1:
            previous = x
        if i==CUT:
            base = x
        if CUT-250<=i<CUT:
            prior.append(x)
        if i>=CUT:
            rows.append(see.describe(x,base,lift,i-CUT))
    check(np.array_equal(d.qpos[qi],truth["q_final"]),"powered endpoint")
    rows.append(see.describe(see.step(d,u[-1],last=True),base,lift,END-CUT))
    check(all(not r["issues"] and r["opposed"] and r["table_gap_mm"]>=50
              and r["slip_since_lift_mm"]<5 and not r["table_touch"] for r in rows),"continued hold")
    check(prior[-1] is previous, "missing final powered sample before cutoff")
    pre = [see.describe(x,base,lift,i-len(prior)) for i,x in enumerate(prior)]
    weight = .00981*mass
    precheck = dict(steps=len(pre),mean_up_N=np.mean([r["hand_up_N"] for r in pre]),
        weight_N=weight,max_motion_to_fork_mm=max(r["center_motion_mm"] for r in pre),
        min_clearance_mm=min(r["table_gap_mm"] for r in pre),
        continuously_opposed=all(r["opposed"] for r in pre),
        clear_of_table=all(not r["table_touch"] for r in pre),
        last_powered=concise(pre[-1]))
    check(supported["table_N"]>.02 and abs(precheck["mean_up_N"]/weight-1)<.05 and
          precheck["continuously_opposed"] and precheck["clear_of_table"] and
          precheck["min_clearance_mm"]>=50 and not any(r["issues"] for r in pre),"unstable fork")
    # Change only group zero availability. Do not change a single target or reset any joint.
    m.opt.disableactuator = 1
    d = restore(m,state)
    fault = []
    for i in range(CUT,END+1):
        x = see.step(d,u[min(i,END-1)],last=i==END)
        if i==CUT:
            for k in ("q","speed","wrist","center","rotation","tips"):
                check(np.array_equal(x[k],base[k]), "fork changed "+k)
        check(not np.any(x["torque"]) and x["hand_generalized_Nm"]==0.
              and x["stage_N"]>0., "nonzero actuator effort or unpowered stage")
        r = see.describe(x,base,lift,i-CUT)
        fault.append(r)
        if r["issues"]:
            break
    # First crossed bound is diagnostic only. No subsequent step is used.
    hold,off = summarize(rows),summarize(fault)
    end = off["valid_until_ms"]
    result = dict(case=key,mass_g=mass,peer_tip=see.peer,manifest_sha256=source["manifest_sha256"],
        wire_stamp=BANK,source_screen_sha256=digest(original),source_trace_sha256=digest(trace),
        controls_sha256=sha(u),shape_sha256=source["shape_sha256"],model_xml_sha256=xmlhash,
        verified_powered_steps=len(u),matched_trace_fields=["t","controls",*fields,"q_final"],
        native_pickup_checks=mass in doc(proof/"summary.json")["frozen_ladders"][name]["checked_pickup_g"],
        integration_state_sha256=sha(state),state_size=len(state),restored_twice=True,
        start_supported=supported,prior_250ms=precheck,
        powered=hold,hand_off=off,powered_at_last_valid_off=concise(rows[end]))
    path = save/(key+".csv")
    with path.open("w",newline="") as f:
        writer = csv.DictWriter(f,fieldnames=["branch",*rows[0]],lineterminator="\n")
        writer.writeheader()
        for branch,series in [("before",pre[-1:]),("powered",rows),("hand_off",fault)]:
            for r in series:
                item = concise(r)
                item["parts"] = json.dumps(item["parts"],sort_keys=True,separators=(",",":"))
                item["issues"] = " | ".join(item["issues"])
                writer.writerow(dict(branch=branch,**item))
    result["history_sha256"] = digest(path)
    write(save/(key+".json"),result)
    print(key, "last in-range ms", end, "first lost opposition ms", off["first_unopposed_ms"])
