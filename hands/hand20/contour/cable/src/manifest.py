"""Generate portable Contour adapter manifest.json (contour.subassembly.v0.2) and cable_spec.json.

Publishes:
  - manifest.json: portable relative STEP paths, exact 4x4 link_role & world_neutral transforms,
    mirror_for_handing flags, and verified world-frame routing placement for neutral/rest/graceful/fist
    across both interchangeable variants ('ss045' baseline and 'w035' custom OEM qualification path).
  - cable_spec.json: reconciled wire/groove/slot dimensions, bending & strength limits (no cycle/rating/
    firmware claims), confirmed dorsal lip datums, little-finger shoe wire-centre vs surface datums,
    and tensioner retainer +X keepout envelopes for the cover/glove owner.
"""
from __future__ import annotations
import json
from pathlib import Path
import numpy as np

import a1_digit as A1
import params as C
import route as R
import lips as L
import parts as P
import build as B
import api as API
import tendon_eval as TE

ROOT = Path(__file__).resolve().parents[1]

# Map internal build.py link names to Contour adapter_contract.json link_roles
LINK_ROLE = {
    "drum": "drum",
    "carrier": "carrier",
    "mcp_wheel": "carrier",
    "proximal": "proximal",
    "pip_wheel": "proximal",
    "middle": "middle",
    "distal": "distal",
    "digit": "palm",
}


def _mat4(M: np.ndarray) -> list[list[float]]:
    return [[round(float(x), 6) for x in row] for row in M]


def _link_transform(digit: str, internal_link: str) -> tuple[str, np.ndarray, dict]:
    """Return (adapter_link_role, T_role_part_at_neutral, kinematic_note)."""
    role = LINK_ROLE[internal_link]
    T = np.eye(4)
    kin = {"type": "rigid"}
    L1 = A1.DIGITS[digit]["L"][0]
    if internal_link == "mcp_wheel":
        kin = {"type": "revolute", "axis_local": "-X", "law": "route.wheel_turn(digit, q)[0]"}
    elif internal_link == "pip_wheel":
        T = A1.tr(0.0, L1, 0.0)
        kin = {"type": "revolute", "axis_local": "-X", "origin_in_proximal_mm": [0.0, L1, 0.0], "law": "route.wheel_turn(digit, q)[1]"}
    elif internal_link == "drum":
        kin = {"type": "revolute", "axis_world": "-X", "law": "route.drum_turn(digit, q)"}
    return role, T, kin


def _routing_placement(variant: str) -> dict:
    """Compute actual world-frame routing waypoints & layout.json wires_palm reconciliation."""
    C.set_variant(variant)
    poses_cfg = C.POSES["poses"]
    wires_palm = C.LAYOUT["wires_palm"]
    out = {}
    for d in C.FINGERS:
        W = API.digit_to_world(d)
        d_out = {"palm_wire_vs_layout_v02_mm": {}, "poses": {}}
        # Compare neutral palm wire segment (drum exit -> spread eyelet) against layout.json wires_palm
        for s, lname in (("D", "dorsal"), ("P", "palmar")):
            seg_local = R.centreline(d, (0, 0, 0, 0), s)[0][1]
            p_drum_w = (W @ np.array([*seg_local[-2], 1.0]))[:3]
            p_eye_w = (W @ np.array([*seg_local[-1], 1.0]))[:3]
            ref_drum = np.array(wires_palm[d][lname][0])
            ref_eye = np.array(wires_palm[d][lname][1])
            d_out["palm_wire_vs_layout_v02_mm"][lname] = dict(
                drum_exit_world=[round(float(x), 3) for x in p_drum_w],
                eyelet_world=[round(float(x), 3) for x in p_eye_w],
                delta_drum_mm=round(float(np.linalg.norm(p_drum_w - ref_drum)), 3),
                delta_eyelet_mm=round(float(np.linalg.norm(p_eye_w - ref_eye)), 3),
            )
        # Actual posed world-frame routing summary for neutral, rest, graceful, fist
        for pname in ("neutral", "rest", "graceful", "fist"):
            if pname == "neutral":
                q_w = [0.0, 0.0, 0.0, 0.0]
            else:
                q_w = list(poses_cfg[pname][d])
            ql = (C.side(d) * q_w[0], q_w[1], q_w[2], q_w[3])
            dt = R.drum_turn(d, ql)
            wt = R.wheel_turn(d, ql)
            strand_len = {}
            for s in "DP":
                pts = R.world(d, ql, s)
                strand_len[s] = round(float(np.linalg.norm(np.diff(pts, axis=0), axis=1).sum()), 2)
            d_out["poses"][pname] = dict(
                q_world_deg=q_w,
                drum_turn_deg=round(float(dt), 2),
                wheel_turn_deg=[round(float(wt[0]), 2), round(float(wt[1]), 2)],
                total_strand_length_mm=strand_len,
                allowed=bool(R.allowed(d, ql)),
            )
        out[d] = d_out
    return out


def build_manifest() -> dict:
    """Construct contour.subassembly.v0.2 manifest covering both ss045 (baseline) and w035 (custom OEM)."""
    variants_block = {}
    for vname in C.VARIANTS:
        C.set_variant(vname)
        parts_list = []
        for d in C.FINGERS:
            W = API.digit_to_world(d)
            F0 = B.frame(d, (0.0, 0.0, 0.0, 0.0))
            for name, ilink, shape, color in B.parts(d):
                role, T_role_part, kin = _link_transform(d, ilink)
                T_world_neutral = W @ F0[ilink]
                bb = shape.BoundingBox()
                parts_list.append(dict(
                    id=f"{d}_{name}",
                    name=name,
                    digit=d,
                    link_role=role,
                    internal_link=ilink,
                    handing="native_little",
                    mirror_for_handing=(C.side(d) < 0),
                    step_path=f"cad/{vname}/{d}/{name}.step",
                    color=color,
                    valid=bool(shape.isValid()),
                    solids=len(shape.Solids()),
                    T_role_part=_mat4(T_role_part),
                    T_world_neutral=_mat4(T_world_neutral),
                    kinematics=kin,
                    bbox_local_mm=dict(
                        x=[round(bb.xmin, 2), round(bb.xmax, 2)],
                        y=[round(bb.ymin, 2), round(bb.ymax, 2)],
                        z=[round(bb.zmin, 2), round(bb.zmax, 2)],
                    ),
                ))
        variants_block[vname] = dict(
            wire_mm=C.WIRE,
            groove_r_mm=C.GROOVE_R,
            eye_hole_r_mm=C.EYE_HOLE,
            wire_slot_r_mm=C.WIRE_SLOT_R,
            qualification=C.VARIANTS[vname]["qualification"],
            world_neutral_assembly_step=f"cad/{vname}/contour_cable_4digits_world_neutral.step",
            digit_posed_assemblies={
                d: {tag: f"cad/{vname}/{d}_cable_{tag}.step" for tag in ("neutral", "graceful", "fist")}
                for d in C.FINGERS
            },
            parts=parts_list,
            routing_placement=_routing_placement(vname),
        )

    C.set_variant(C.DEFAULT_VARIANT)
    return dict(
        schema="contour.subassembly.v0.2",
        subassembly="cable",
        owner="contour/cable",
        status="CAD + CPU geometric verification only; no hardware built, pull-tested, or fatigue-cycled.",
        default_variant=C.DEFAULT_VARIANT,
        available_variants=list(C.VARIANTS.keys()),
        inputs_schema=dict(
            profile=C.PROFILE.get("schema"),
            layout=C.LAYOUT.get("schema"),
            poses=C.POSES.get("schema"),
        ),
        frozen_datums_checked=dict(
            drum_radius_mm=C.DRUM_R,
            drum_centres_world_mm={d: C.LAYOUT["drums"][d]["centre"] for d in C.FINGERS},
            local_wire_lane_x_mm=[-8.30, -5.50],
            little_bend_limit="5.4*MCP + 7.7*PIP + 7.2*DIP <= 1587.6 deg (MCP wheel turn <= 294.0 deg)",
            palmar_dowel_deleted=True,
            dorsal_dowel_spec="Ø2 at X=-1.60, Y=0; L=6 MCP (Z=-1..5), L=5 PIP (Z=-1..4)",
        ),
        # Top-level parts alias points to default_variant ('ss045') for direct contourcad.adapter consumption
        parts=variants_block[C.DEFAULT_VARIANT]["parts"],
        variants=variants_block,
        reproduce_commands=[
            "./run.sh 60 src/tendon_eval.py",
            "./run.sh 180 src/independent.py",
            "./run.sh 240 src/verify.py",
            "./run.sh 60 src/manifest.py",
            "./run.sh 600 src/build.py --variant both index middle ring little",
        ],
    )


def build_cable_spec() -> dict:
    """Construct cable_spec.json required by contour.subassembly.v0.2 adapter_contract.json."""
    te = TE.evaluate()
    cand_by_id = {c["id"]: c for c in te["candidates"]}

    variant_specs = {}
    for vname, v in C.VARIANTS.items():
        C.set_variant(vname)
        d = v["wire"]
        gr = v["groove_r"]
        lip_imr_c, lip_imr_rho = L.lip("index", 0)
        lip_lit_c, lip_lit_rho = L.lip("little", 0)
        variant_specs[vname] = dict(
            label=v["label"],
            qualification=v["qualification"],
            wire_od_bare_mm=d,
            coating_policy="bare_only (PA12 0.45->0.61 mm exceeds 0.60 mm lane pitch)",
            groove_r_mm=gr,
            groove_width_mm=round(2.0 * gr, 3),
            lane_pitch_mm=C.PITCH,
            wire_to_wire_gap_mm=round(C.PITCH - d, 3),
            wheel_groove_rib_mm=round(C.PITCH - 2.0 * gr, 3),
            wheel_outer_rim_wall_mm=round((C.X_P2 - C.WHEEL_X[0]) - gr, 3),
            eyelet_hole_dia_mm=round(2.0 * v["eye_hole"], 3),
            wire_entry_slot_dia_mm=round(2.0 * v["wire_slot_r"], 3),
            palm_window_clearance_mm=round(0.525 - d / 2.0, 3),
            dorsal_lip=dict(
                surface_radius_mm=C.LIP_R,
                wire_centre_radius_mm=round(lip_imr_rho, 3),
                gap_to_seated_wire_mm=C.LIP_GAP,
                palmar_keeper_pins="dropped (wire crosses Y=-1.0 during flexion)",
                index_middle_ring_lip_centre_yz=[round(lip_imr_c[0], 3), round(lip_imr_c[1], 3)],
                little_lip_centre_yz=[round(lip_lit_c[0], 3), round(lip_lit_c[1], 3)],
            ),
            little_finger_shoes=dict(
                z_865_datum="wire_centre",
                wire_centre_z_mm=8.65,
                wire_centre_radius_mm=C.SHOE_R,
                shoe_surface_radius_mm=round(C.SHOE_R - d / 2.0, 3),
                shoe_surface_top_z_mm=round(8.65 - d / 2.0, 3),
                carrier_shoe_y_mm=-21.0,
                proximal_shoe_y_mm=17.52,
            ),
            evidence_and_limits=cand_by_id["ss316_045_7x19" if vname == "ss045" else "w_035_7x19_unverified"],
        )

    C.set_variant(C.DEFAULT_VARIANT)
    keepouts = {d: API.side_adjuster_keepout(d) for d in C.FINGERS}

    return dict(
        schema="contour.cable_spec.v0.2",
        practical_selection=dict(
            selected_baseline="ss045",
            justification=(
                "0.45 mm bare 6x19-WSC (7x19) stainless steel (Carl Stahl SE000022: 145 N MBL / Strand "
                "CB-0018-719-CS: 146.8 N 316 SS or 164.6 N 304 SS) is the only metallic candidate in the "
                "Contour envelope with independently verified stock-SKU MBL and D_root/d >= 18:1 absolute min "
                "(23.0 on little MCP R=5.4, 23.6 on R=5.3 lip/eyelet). 0.35 mm stranded tungsten (w035) is "
                "retained as a reproducible custom OEM qualification path only (no stock SKU MBL or CBOS curve; "
                "never substitute solid tungsten wire)."
            ),
            anti_claims=[
                "No cycle-life claim (bench reversing-bend CBOS + R5.5 shoe test T2 required).",
                "No safety-rating or safe-grip claim (static pull T1 required).",
                "No firmware qualification claim (DIP torque cap <=0.277 N*m is an unverified system requirement).",
            ],
        ),
        forces_N=te["forces_N"],
        variants=variant_specs,
        tensioner_retainer_plus_x_keepout=keepouts,
        dorsal_dowel_interface=dict(
            palmar_dowel_deleted=True,
            dorsal_dowel_dia_mm=C.DOWEL_D,
            dorsal_dowel_x_mm=C.DOWEL_X,
            mcp_z_mm=list(C.DOWEL_MCP_Z),
            pip_z_mm=list(C.DOWEL_PIP_Z),
        ),
        main_system_integration_links=dict(
            adapter_interface="interface/ADAPTER_INTERFACE.md",
            adapter_contract="interface/config/adapter_contract.json",
            blockers_and_keepouts="interface/BLOCKERS_AND_KEEPOUTS.md",
            cable_datums="hands/hand20/contour/cable/contour-cable.md",
            cable_manifest="hands/hand20/contour/cable/manifest.json",
        ),
    )


if __name__ == "__main__":
    m = build_manifest()
    s = build_cable_spec()
    (ROOT / "manifest.json").write_text(json.dumps(m, indent=1))
    (ROOT / "cable_spec.json").write_text(json.dumps(s, indent=1))
    print(f"Wrote manifest.json ({len(m['parts'])} default parts, variants={m['available_variants']}) and cable_spec.json")
