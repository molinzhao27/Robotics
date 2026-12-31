"""Portable unit tests for slim.loads.trial_duty (zero local file dependencies)."""
from __future__ import annotations

import json
import math

import pytest

from slim.loads.trial_duty import audit as A


def _base_replay(*, frames, publishable=False, clean_soft=True, no_go=None,
                 geom_id='geom_test', manifest_sha='a' * 64, stride=33, cap=0.21):
    return dict(
        schema='hand20.slim.trial_replay.v0.2',
        qualification='simulation_replay_only',
        publishable=publishable,
        provenance=dict(
            rig='slim', geometry_id=geom_id, variant='mechanical',
            part_count=446, provisional=not publishable, manifest_sha256=manifest_sha,
        ),
        trial=dict(name='sphere', case='synthetic_sphere'),
        simulation_config=dict(dt_s=0.001, stride_steps=stride, torque_cap_Nm=cap),
        verdict=dict(whole_pickup=dict(
            whole_pickup_class='clean_whole_pickup_full_soft' if clean_soft and not no_go else 'rejected_early_snag',
            clean_whole_pickup_full_soft=clean_soft and not no_go,
            clean_whole_pickup_hybrid=False,
            false_clean_prevented=bool(no_go),
            no_go_reasons=list(no_go or []),
            full_sequence_contacts=dict(buckets=dict(soft_elastomer_pad=dict(peak_normal_N=2.0, impulse_fraction=1.0))),
        )),
        frames=frames,
    )


def test_per_joint_hand_calculated_rms_and_near_bound_dwell():
    # Non-uniform timestamps: t = [0.0, 1.0, 3.0] -> midpoint weights w = [0.5, 1.5, 1.0], total = 3.0 s
    # thumb_opposition: [0.10, 0.21, 0.20] (cap=0.21 -> 0.21 >= 99% cap, 0.20 >= 95% cap, both >= 90% cap)
    frames = [
        dict(t_s=0.0, phase='close', joint_torques_Nm={'thumb_opposition': 0.10, 'index_mcp': 0.05}),
        dict(t_s=1.0, phase='hold', joint_torques_Nm={'thumb_opposition': 0.21, 'index_mcp': 0.05}),
        dict(t_s=3.0, phase='hold', joint_torques_Nm={'thumb_opposition': 0.20, 'index_mcp': 0.05}),
    ]
    rec = A.audit_recording(_base_replay(frames=frames, stride=1, cap=0.21), label='per_joint_test')
    assert rec['effort_available'] is True
    assert rec['per_joint_available'] is True
    assert rec['clipped'] is True
    assert rec['bound_kind'] == 'lower_bound'

    to = rec['per_joint']['thumb_opposition']
    want_rms = math.sqrt((0.5 * 0.10**2 + 1.5 * 0.21**2 + 1.0 * 0.20**2) / 3.0)
    assert to['peak_Nm'] == pytest.approx(0.21)
    assert to['time_weighted_rms_Nm'] == pytest.approx(want_rms, abs=1e-5)
    assert to['dwell']['ge_99pct_cap_s'] == pytest.approx(1.5)
    assert to['dwell']['ge_95pct_cap_s'] == pytest.approx(2.5)
    assert to['dwell']['ge_90pct_cap_s'] == pytest.approx(2.5)
    assert to['dwell']['ge_40pct_rated_s'] == pytest.approx(2.5)


def test_v02_scalar_replay_reports_per_joint_gap_and_sparse_lower_bound():
    frames = [
        dict(t_s=0.000, phase='approach', peak_torque_Nm=0.04, at_cap=False),
        dict(t_s=0.033, phase='hold', peak_torque_Nm=0.12, at_cap=False),
        dict(t_s=0.066, phase='hold', peak_torque_Nm=0.10, at_cap=False),
    ]
    rec = A.audit_recording(_base_replay(frames=frames, stride=33), label='v02_scalar')
    assert rec['effort_available'] is True
    assert rec['per_joint_available'] is False
    assert rec['per_joint'] == {}
    assert 'per_joint_torque_Nm' in rec['missing_channels']
    assert 'motor_current_A' in rec['missing_channels']
    assert rec['bound_kind'] == 'lower_bound'
    assert any('sparse_sampling_33x' in r for r in rec['lower_bound_reasons'])
    assert rec['envelope_20joint_max']['peak_Nm'] == pytest.approx(0.12)
    assert 'hold' in rec['by_phase_envelope']


def test_absent_effort_reports_gap_never_fabricates():
    frames = [dict(t_s=0.0, phase='hold'), dict(t_s=0.1, phase='hold')]
    rec = A.audit_recording(_base_replay(frames=frames), label='no_effort')
    assert rec['effort_available'] is False
    assert rec['per_joint_available'] is False
    assert rec['envelope_20joint_max']['available'] is False


def test_invalid_grasp_is_never_credited_and_provenance_enforced():
    frames = [dict(t_s=0.0, phase='hold', peak_torque_Nm=0.18, at_cap=False)]
    bad_grasp = A.audit_recording(
        _base_replay(frames=frames, clean_soft=False, no_go=['prelift_excessive_rotation']),
        label='invalid_lateral',
    )
    assert bad_grasp['grasp']['valid'] is False
    assert bad_grasp['grasp']['credited'] is False
    assert bad_grasp['final_eligible'] is False

    mismatch = A.audit_recording(
        _base_replay(frames=frames, publishable=False, geom_id='old_geom'),
        label='stale_geom',
        expect_geometry_id='new_geom',
    )
    assert mismatch['provenance_match'] is False
    assert mismatch['historic_or_provisional'] is True
    assert mismatch['final_eligible'] is False


def test_suite_and_report_portable_no_personal_paths(tmp_path):
    p = tmp_path / 'sample.replay.json'
    frames = [
        dict(t_s=0.0, phase='close', peak_torque_Nm=0.08, at_cap=False),
        dict(t_s=1.0, phase='hold', peak_torque_Nm=0.12, at_cap=False),
    ]
    p.write_text(json.dumps(_base_replay(frames=frames)))
    suite = A.audit_suite([('sample', p)])
    assert suite['counts'] == {'total': 1, 'credited_valid': 1, 'rejected_not_credited': 0}
    md = A.format_report(suite)
    assert 'Provisional' in md and 'not' in md.lower()
    assert '/Users/' not in md and '/home/' not in md


def _make_paired_sidecar(replay_doc, replay_sha, *, n_steps=10, clip_step=5, pre_peak=0.225):
    joints = [f'j{i:02d}' for i in range(20)]
    replay_doc['commanded'] = {'joint_names': joints}
    replay_doc['simulation_config']['solver_steps_instrumented'] = n_steps
    # Sparse replay only captures steps 0 and 9 (missing the transient clip at step 5!)
    t_s = [round(i * 0.001, 6) for i in range(n_steps)]
    tau = [[0.0] * 20 for _ in range(n_steps)]
    pre = [[0.0] * 20 for _ in range(n_steps)]
    for i in range(n_steps):
        tau[i][0] = 0.10
        pre[i][0] = 0.10
    tau[clip_step][0] = -0.21
    pre[clip_step][0] = -pre_peak
    replay_doc['frames'] = [
        dict(step=0, t_s=t_s[0], phase='close', peak_torque_Nm=0.10, at_cap=False),
        dict(step=n_steps - 1, t_s=t_s[-1], phase='hold', peak_torque_Nm=0.10, at_cap=False),
    ]
    return dict(
        schema=A.SIDECAR_SCHEMA,
        qualification='simulation_instrumentation_only',
        eligible_or_publishable=False,
        publishable=False,
        thermal_or_current_model=None,
        provenance=dict(
            replay_schema=replay_doc['schema'],
            replay_sha256=replay_sha,
            geometry_id=replay_doc['provenance']['geometry_id'],
            manifest_sha256=replay_doc['provenance']['manifest_sha256'],
        ),
        trial=dict(dt_s=0.001, steps=n_steps),
        actuators=dict(
            count=20,
            joint_names=list(joints),
            torque_cap_Nm=[0.21] * 20,
            pre_cap_cmd_available=True,
            pre_cap_clamp_max_err_Nm=0.0,
        ),
        series=dict(t_s=t_s, torque_Nm=tau, pre_cap_cmd_Nm=pre),
    )


def test_sidecar_sha_binding_full_rate_vs_sparse_confidence(tmp_path):
    import gzip

    rep = _base_replay(frames=[], stride=9, cap=0.21)
    sc = _make_paired_sidecar(rep, 'placeholder')
    rep_bytes = json.dumps(rep).encode('utf-8')
    rep_sha = A._sha256_bytes(rep_bytes)
    sc['provenance']['replay_sha256'] = rep_sha

    rep_path = tmp_path / 'trial.replay.json'
    sc_path = tmp_path / 'trial.effort.json.gz'
    rep_path.write_bytes(rep_bytes)
    sc_path.write_bytes(gzip.compress(json.dumps(sc).encode('utf-8')))

    suite = A.audit_suite([('matched', rep_path)], sidecar_paths={'matched': sc_path})
    rec = suite['recordings'][0]
    assert rec['per_joint_available'] is True
    assert rec['sidecar']['replay_sha256_bound'] is True
    assert rec['clipped'] is True
    # Sparse 30Hz missed the transient 0.21 Nm clip at step 5; full-rate 1000Hz caught it!
    svf = rec['sparse_vs_full_rate']
    assert svf['sparse_peak_Nm'] == pytest.approx(0.10)
    assert svf['full_rate_peak_Nm'] == pytest.approx(0.21)
    assert svf['peak_missed_by_sparse_Nm'] == pytest.approx(0.11)
    assert svf['full_rate_pre_cap_peak_Nm'] == pytest.approx(0.225)
    assert rec['per_joint']['j00']['pre_cap_overshoot_Nm'] == pytest.approx(0.015)
    assert 'motor_current_A' in rec['missing_channels']
    assert 'per_joint_torque_Nm' not in rec['missing_channels']

    md = A.format_report(suite)
    assert 'Full-Rate (`1000 Hz`) 20-Joint Sidecar' in md
    assert '/Users/' not in md and '/home/' not in md


@pytest.mark.parametrize('mutator,why', [
    (lambda sc, rep: sc['provenance'].update(replay_sha256='0' * 64), 'replay_sha256_mismatch'),
    (lambda sc, rep: sc['provenance'].update(geometry_id='wrong_geom'), 'geometry_id_mismatch'),
    (lambda sc, rep: sc.update(thermal_or_current_model={'current_A': 1.0}), 'fictitious_thermal'),
    (lambda sc, rep: sc.update(publishable=True), 'must_not_be_eligible_or_publishable'),
    (lambda sc, rep: sc['actuators']['joint_names'].reverse(), 'joint_names_mismatch'),
    (lambda sc, rep: sc['series']['torque_Nm'][0].__setitem__(0, 0.19), 'frame_peak_parity_mismatch'),
])
def test_sidecar_mismatch_negative_controls_rejected(mutator, why):
    rep = _base_replay(frames=[], stride=9, cap=0.21)
    sc = _make_paired_sidecar(rep, 'b' * 64)
    mutator(sc, rep)
    with pytest.raises(A.SidecarMismatchError, match=why):
        A.audit_recording(rep, label='bad', sha256='b' * 64, sidecar=sc)
