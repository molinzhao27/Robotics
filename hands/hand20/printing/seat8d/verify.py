"""Fail-closed readback of the independent trial. No changes to production or to guard state."""
from pathlib import Path
import runpy
import sys
import tempfile

import cadquery as cq
from audit8d import FROZEN_REVISION, stock_context, CAP, NAIL, PAIR, PINS, check, material, one, read, sha
from meshes import load_bed, test
from seat import volume
from preflight import crosscheck


def run(j):
    for key in PINS:
        j.input(key)
    for name in j.parts:
        j.stl(name)
    seat=read(j.proof/'seat.json')
    baseline=read(j.proof/'baseline.json')
    check(baseline['pins']==PINS, 'source provenance')
    check(baseline.get("frozen_trial_revision")==FROZEN_REVISION and
          baseline.get("stock")==stock_context(j.manifest),"restart from baseline for this stock context")
    meshes=read(j.proof/'meshes.json')
    artifacts={**seat['files'],**{r['file']:r['sha256'] for r in meshes['items'].values()}}
    check({path.name:sha(path) for path in j.geo.iterdir()}==artifacts, 'geometry inventory')
    images=read(j.proof/'drawing.json')['paths']
    for name,value in images.items():
        check(sha(j.out/name)==value,'drawing')
    # Exercise the standalone three-argument command on the pinned pair in a new directory.
    script=Path(__file__).with_name('apply_cap.py')
    with tempfile.TemporaryDirectory(dir=j.work) as temp:
        created=Path(temp)/'trial.brep'
        old=sys.argv
        try:
            sys.argv=[str(script),str(j.path('native')),str(j.out),str(created)]
            runpy.run_path(str(script),run_name='__main__')
        finally:
            sys.argv=old
        body=one(cq.Shape.importBrep(str(created)),'standalone readback')
        cap=j.candidate()
        sym=[material(a.cut(b)) for a,b in ((body,cap),(cap,body))]
        check(not any(r['solids'] for r in sym) and
              abs(volume(body)['mm3']-seat['new_cap']['volume']['mm3'])<.0001, 'tool delta')
    mesh=test(*(load_bed(j,k) for k in PAIR))
    check(mesh['empty'] and abs(mesh['distance']['mm']-meshes['tests']['new_pair']['distance']['mm'])<1e-6,
          'actual mesh gap')
    fit=read(j.proof/'localfit.json')
    access=read(j.proof/'access.json')
    sec=read(j.proof/'sections.json')
    diag=read(j.proof/'motion/summary.json')
    check(all(r['closed'] for r in sec['items'].values()) and
          min(r['floor_to_lower_skin']['mm'] for r in fit['floors'])>=.55 and
          not fit['cut_in_core_span']['solids'] and not access['envelope']['outside']['solids']
          and len(access['neighbours'])==28 and not diag['shortfalls'] and diag['pose_count']==12
          and not diag['guard_release'], 'incomplete proof')
    controls={'native_intersection_mm3':baseline['native_common']['mm3'],
              "rejected_float32_cap_faces":meshes["failed_angular_control"]["nonpositive_orientation"],
              'distal_only_shared_area_mm2':seat['distal_only_failed_control']['skin']['area_mm2'],
              'coarse_cap_false_overlap_mm3':meshes['tests']['coarse_updated']['intersection_mm3']}
    check(all(v>0 for v in controls.values()), 'missing negative controls')
    check(seat['new_skin']['area_mm2']==0 and seat['outside_original']['solids']==0 and
          seat['exact']['closest']['mm']>.012 and seat['exact']['common']['solids']==0, 'CAD result')
    check(min(r["floor_to_rolled_skin"]["mm"] for r in fit["floors"]) >
          fit["original_center_to_roll"]["mm"] and len(fit["floors"])==3 and
          all(r["unchanged"] for r in fit["lands"]["P4"].values()) and
          fit["lands"]["P2"]["max_recessed_xy_mm2"]<=.6 and
          fit["lands"]["P2"]["unchanged"]["largest_z_change_mm"]<1e-6 and
          fit["lands"]["P2"]["shoulder"]["largest_z_change_mm"]>.6 and
          not sec["items"][CAP]["topology_differences"] and
          all(s["maximum_islands"]==1 for s in sec["items"].values()),"attachment and mesh controls")
    crosscheck(j)
    proof={p.relative_to(j.proof).as_posix():sha(p) for p in sorted(j.proof.rglob('*.json'))
           if p.name!='verify.json'}
    source={f.name:sha(f) for f in sorted(Path(__file__).parent.iterdir())
            if f.suffix in ('.py','.json')}
    j.save('verify',dict(scope='Optional 8d dry fit only', nominal_seat_pass=True,
                         disposition="Detached dry-fit geometry. Hold release, installation, adhesive and actuation.",
                         exact_gap_mm=seat["exact"]["closest"]["mm"], affected_P2_upper_mm2=.60,
                         stock=baseline["stock"], trial_signed=False, unchanged_nail=True, unchanged_kinematics=True, assembly_release=False,
                         external_pins_rechecked=len(PINS), plate_meshes_verified=len(j.parts),
                         failed_controls=controls, standalone_replay_symmetric_difference=sym,
                         reopened_pair=mesh, geometric_files=artifacts, diagrams=images,
                         proofs=proof, source=source, production_changes=False,
                         print_authorization=False, retention_qualified=False, motor_approval=False))
    print('Final independent dry-fit review passed. Production and attachment holds retained.')
