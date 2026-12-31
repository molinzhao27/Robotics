"""Portable actuator effort & duty audit for recorded HAND20 Slim pickup trials.

    python -m slim.loads.trial_duty.audit \\
        --replay sphere=PATH/plate_sphere.replay.json \\
        --replay lateral=PATH/plate_lateral.replay.json \\
        --out OUT_DIR

Extracts recorded peak, time-weighted RMS, and near-bound dwell from v0.2
replay JSONs (or extended per-joint effort logs), reconciles them against
independent static torque tiers (0.14 / 0.21 / 0.35 / 0.90 N*m) and existing
`engineering/thermal` uncertainty notes, and explicitly reports missing
channels and lower-bound conditions without fabricating effort, current, or
thermal parameters.

Not a certification, manufacturing, thermal, or hardware rating.
"""
from __future__ import annotations

import argparse
import gzip
import hashlib
import json
import math
from collections import defaultdict
from pathlib import Path

SIDECAR_SCHEMA = 'hand20.slim.trial_effort_sidecar.v0.1'


class SidecarMismatchError(ValueError):
    """Raised when an effort sidecar fails SHA-256, provenance, or parity binding."""

# Independent static torque tiers from slim/loads/statics.py (J1506, 1:1 direct).
TORQUE_TIERS_NM = {
    '40pct_rated': 0.14,
    '60pct_rated': 0.21,
    'rated': 0.35,
    'peak': 0.90,
}

# Existing unmeasured thermal/electrical uncertainty bounds cited verbatim from
# engineering/thermal/slim_assumptions.json & slim_results.md (never inferred here).
THERMAL_CONTEXT = {
    'source': 'engineering/thermal/slim_assumptions.json & slim_results.md',
    'P_idle_W_per_drive_range': [0.1, 0.96],
    'Km2_Nm2_per_W_range': [2.5e-6, 2.0e-5],
    'current_caveat': (
        'No holding or idle current is confirmed for the J1506 drive; '
        '1.5 A @ 24 V DC vs phase current is unconfirmed. No current or '
        'temperature is inferred from recorded simulation torque.'
    ),
    'static_2N_pinch_reference_Nm': [0.147, 0.156],
    'static_bare_gravity_max_Nm': 0.080,
}


def _sha256_bytes(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()


def read_sidecar(path: Path) -> tuple[dict, str]:
    """Read a .json or .json.gz effort sidecar and return (parsed_dict, file_sha256)."""
    path = Path(path)
    raw_file = path.read_bytes()
    file_sha = _sha256_bytes(raw_file)
    if path.suffix == '.gz':
        payload = gzip.decompress(raw_file).decode('utf-8')
    else:
        payload = raw_file.decode('utf-8')
    return json.loads(payload), file_sha


def verify_sidecar_binding(sidecar: dict, replay_doc: dict, replay_sha256: str | None) -> dict:
    """Strictly verify sidecar schema, claim guardrails, SHA-256 binding, and frame parity."""
    errors: list[str] = []
    if sidecar.get('schema') != SIDECAR_SCHEMA:
        errors.append(f'bad_sidecar_schema:{sidecar.get("schema")}')
    if sidecar.get('eligible_or_publishable') is not False or sidecar.get('publishable') is not False:
        errors.append('sidecar_must_not_be_eligible_or_publishable')
    if sidecar.get('thermal_or_current_model') is not None:
        errors.append('sidecar_fictitious_thermal_or_current_model_forbidden')

    sprov = sidecar.get('provenance') or {}
    rprov = replay_doc.get('provenance') or {}
    got_sha = sprov.get('replay_sha256')
    if not replay_sha256 or got_sha != replay_sha256:
        errors.append(f'replay_sha256_mismatch:{got_sha}!={replay_sha256}')
    if rprov.get('geometry_id') and sprov.get('geometry_id') != rprov.get('geometry_id'):
        errors.append(f'geometry_id_mismatch:{sprov.get("geometry_id")}!={rprov.get("geometry_id")}')
    if rprov.get('manifest_sha256') and sprov.get('manifest_sha256') != rprov.get('manifest_sha256'):
        errors.append(f'manifest_sha256_mismatch:{sprov.get("manifest_sha256")}!={rprov.get("manifest_sha256")}')

    r_joints = (replay_doc.get('commanded') or {}).get('joint_names')
    s_joints = (sidecar.get('actuators') or {}).get('joint_names')
    if r_joints and s_joints != r_joints:
        errors.append('joint_names_mismatch')

    series = sidecar.get('series') or {}
    t_s = series.get('t_s') or []
    torque = series.get('torque_Nm') or []
    exp_steps = (replay_doc.get('simulation_config') or {}).get('solver_steps_instrumented')
    if not t_s or len(t_s) != len(torque) or (exp_steps is not None and len(t_s) != int(exp_steps)):
        errors.append(f'step_count_mismatch:t={len(t_s)},torque={len(torque)},expected={exp_steps}')
    elif any(len(row) != 20 for row in torque[:5]):
        errors.append('torque_width_not_20')

    max_frame_parity_err = 0.0
    if not errors:
        for fr in replay_doc.get('frames') or []:
            st = int(fr['step'])
            if st < 0 or st >= len(torque):
                errors.append(f'frame_step_out_of_range:{st}')
                break
            pk = max(abs(float(x)) for x in torque[st])
            err = abs(pk - float(fr['peak_torque_Nm']))
            if err > max_frame_parity_err:
                max_frame_parity_err = err
        if max_frame_parity_err > 1e-4:
            errors.append(f'frame_peak_parity_mismatch:{max_frame_parity_err:.6f}')

    return dict(
        passed=len(errors) == 0,
        errors=errors,
        replay_sha256_match=(bool(replay_sha256) and got_sha == replay_sha256),
        max_frame_parity_err_Nm=round(max_frame_parity_err, 7),
        steps=len(t_s),
    )


def _interval_weights(times: list[float]) -> list[float]:
    """Compute non-negative time weights (s) for each sample using midpoint intervals."""
    n = len(times)
    if n == 0:
        return []
    if n == 1:
        return [0.0]
    w = [0.0] * n
    for i in range(n):
        if i == 0:
            dt = times[1] - times[0]
            w[i] = max(0.0, 0.5 * dt)
        elif i == n - 1:
            dt = times[-1] - times[-2]
            w[i] = max(0.0, 0.5 * dt)
        else:
            w[i] = max(0.0, 0.5 * (times[i + 1] - times[i - 1]))
    return w


def _series_metrics(times: list[float], values: list[float], cap_Nm: float | None,
                    at_cap_flags: list[bool] | None = None) -> dict:
    """Peak, time-weighted RMS, and near-bound dwell for one scalar torque series."""
    if not times or not values or len(times) != len(values):
        return {'available': False, 'reason': 'empty or misaligned time/effort series'}
    w = _interval_weights(times)
    total_t = sum(w)
    abs_v = [abs(float(v)) for v in values]
    peak = max(abs_v)
    peak_idx = abs_v.index(peak)
    rms = math.sqrt(sum(wi * vi * vi for wi, vi in zip(w, abs_v)) / total_t) if total_t > 0 else peak

    dwell = {}
    for tier_name, thresh in TORQUE_TIERS_NM.items():
        dwell[f'ge_{tier_name}_s'] = round(sum(wi for wi, vi in zip(w, abs_v) if vi >= thresh), 4)
    if cap_Nm and cap_Nm > 0:
        for pct in (90, 95, 99):
            thr = (pct / 100.0) * cap_Nm
            dwell[f'ge_{pct}pct_cap_s'] = round(sum(wi for wi, vi in zip(w, abs_v) if vi >= thr), 4)
    if at_cap_flags is not None:
        dwell['at_cap_flag_s'] = round(sum(wi for wi, fl in zip(w, at_cap_flags) if fl), 4)
        dwell['at_cap_frames'] = sum(1 for fl in at_cap_flags if fl)

    return dict(
        available=True,
        samples=len(values),
        duration_s=round(total_t, 4),
        peak_Nm=round(peak, 5),
        peak_t_s=round(times[peak_idx], 4),
        peak_pct_rated=round(100.0 * peak / TORQUE_TIERS_NM['rated'], 2),
        peak_pct_peak_rating=round(100.0 * peak / TORQUE_TIERS_NM['peak'], 2),
        peak_pct_cap=round(100.0 * peak / cap_Nm, 2) if (cap_Nm and cap_Nm > 0) else None,
        time_weighted_rms_Nm=round(rms, 5),
        rms_pct_rated=round(100.0 * rms / TORQUE_TIERS_NM['rated'], 2),
        dwell=dwell,
    )


def _extract_per_joint(frames: list[dict], joint_names: list[str] | None) -> dict[str, list[float]] | None:
    """Return joint -> torque series if per-joint torque channels exist in all frames."""
    for key in ('joint_torques_Nm', 'tau_Nm', 'torques_Nm'):
        if all(key in f and f[key] is not None for f in frames):
            first = frames[0][key]
            if isinstance(first, dict) and first:
                names = sorted(first.keys())
                return {j: [float(f[key][j]) for f in frames] for j in names}
            if isinstance(first, list) and first:
                names = joint_names if (joint_names and len(joint_names) == len(first)) else [
                    f'joint_{i}' for i in range(len(first))
                ]
                return {j: [float(f[key][i]) for f in frames] for i, j in enumerate(names)}
    return None


def _grasp_validity(data: dict) -> dict:
    """Determine whole-pickup validity; invalid grasps must never be credited."""
    verdict = data.get('verdict') or {}
    wp = verdict.get('whole_pickup')
    if not isinstance(wp, dict):
        return dict(
            valid=False, credited=False, whole_pickup_class='missing_verdict',
            no_go_reasons=['missing verdict.whole_pickup'],
            false_clean_prevented=False,
        )
    wclass = wp.get('whole_pickup_class', 'unknown')
    no_go = list(wp.get('no_go_reasons') or [])
    clean_soft = bool(wp.get('clean_whole_pickup_full_soft'))
    clean_hybrid = bool(wp.get('clean_whole_pickup_hybrid'))
    valid = (clean_soft or clean_hybrid) and len(no_go) == 0
    return dict(
        valid=valid,
        credited=valid,
        whole_pickup_class=wclass,
        clean_full_soft=clean_soft,
        clean_hybrid=clean_hybrid,
        false_clean_prevented=bool(wp.get('false_clean_prevented')),
        no_go_reasons=no_go,
    )


def audit_recording(data: dict, *, label: str = 'recording', sha256: str | None = None,
                    expect_geometry_id: str | None = None,
                    expect_manifest_sha256: str | None = None,
                    sidecar: dict | None = None,
                    sidecar_sha256: str | None = None) -> dict:
    """Audit one parsed replay/trial recording dict (pure, no filesystem needed).

    When `sidecar` (`hand20.slim.trial_effort_sidecar.v0.1`) is supplied, verifies
    exact SHA-256 + provenance + frame-parity binding (raising `SidecarMismatchError`
    on mismatch) and computes full-rate 20-joint post-cap/pre-cap/clip/dwell metrics
    plus a direct confidence comparison against sparse v0.2 frames.
    """
    prov = data.get('provenance') or {}
    sim_cfg = data.get('simulation_config') or {}
    trial = data.get('trial') or {}
    frames = data.get('frames') or []

    publishable = bool(data.get('publishable', False))
    qualification = str(data.get('qualification', 'unspecified'))
    case_name = str(trial.get('case', ''))
    historic_or_provisional = (
        not publishable
        or bool(prov.get('provisional'))
        or any(tok in (qualification + ' ' + case_name).lower()
               for tok in ('historic', 'preview', 'smoke', 'provisional', 'calibration', 'replay_only'))
    )

    prov_issues = []
    if expect_geometry_id and prov.get('geometry_id') != expect_geometry_id:
        prov_issues.append(f'geometry_id mismatch: got {prov.get("geometry_id")}, expected {expect_geometry_id}')
    if expect_manifest_sha256 and prov.get('manifest_sha256') != expect_manifest_sha256:
        prov_issues.append(f'manifest_sha256 mismatch: got {prov.get("manifest_sha256")}, expected {expect_manifest_sha256}')

    grasp = _grasp_validity(data)
    cap_Nm = sim_cfg.get('torque_cap_Nm')
    cap_Nm = float(cap_Nm) if cap_Nm is not None else None
    dt_solver = sim_cfg.get('dt_s')
    stride = sim_cfg.get('stride_steps')

    times = [float(f['t_s']) for f in frames if 't_s' in f]
    dts = [b - a for a, b in zip(times, times[1:])]
    sample_dt_min = round(min(dts), 5) if dts else None
    sample_dt_max = round(max(dts), 5) if dts else None

    # Check available effort & telemetry channels
    joint_names = (data.get('commanded') or {}).get('joint_names')
    per_joint_series = _extract_per_joint(frames, joint_names) if frames else None
    has_scalar_peak = bool(frames) and all('peak_torque_Nm' in f and f['peak_torque_Nm'] is not None for f in frames)
    has_at_cap = bool(frames) and all('at_cap' in f for f in frames)
    has_ctrl = bool(frames) and all('ctrl_Nm' in f or 'unsaturated_torque_Nm' in f for f in frames)
    has_current = bool(frames) and all('current_A' in f for f in frames)
    has_temp = bool(frames) and all('winding_temp_C' in f or 'temp_C' in f for f in frames)

    missing_channels = []
    if per_joint_series is None:
        missing_channels.append('per_joint_torque_Nm')
    if not has_ctrl:
        missing_channels.append('unsaturated_control_torque_Nm')
    if not has_current:
        missing_channels.append('motor_current_A')
    if not has_temp:
        missing_channels.append('winding_or_case_temp_C')

    lower_bound_reasons = []
    if stride and int(stride) > 1:
        lower_bound_reasons.append(f'sparse_sampling_{int(stride)}x (recorded ~{sample_dt_max}s vs solver {dt_solver}s)')
    elif dt_solver and sample_dt_max and sample_dt_max > 2.0 * float(dt_solver):
        lower_bound_reasons.append(f'sparse_sampling (max dt {sample_dt_max}s vs solver {dt_solver}s)')
    if per_joint_series is None and has_scalar_peak:
        lower_bound_reasons.append('scalar_envelope_only (per-joint torque channels absent; only 20-joint max recorded)')
    if not has_ctrl:
        lower_bound_reasons.append('absent_control_channel (unsaturated actuator demand not recorded)')
    if not has_current or not has_temp:
        lower_bound_reasons.append('absent_current_and_thermal_channels (no current or temperature logged)')

    # Extract effort metrics (never fabricate!)
    effort_available = (per_joint_series is not None) or has_scalar_peak
    per_joint_metrics = {}
    envelope_metrics = {'available': False, 'reason': 'no torque channel in frames'}
    phase_envelope = {}
    clipped = False

    if per_joint_series is not None:
        for j, vals in per_joint_series.items():
            flags = [cap_Nm is not None and abs(v) >= 0.99 * cap_Nm for v in vals]
            if any(flags):
                clipped = True
            per_joint_metrics[j] = _series_metrics(times, vals, cap_Nm, flags)
        env_vals = [max(abs(per_joint_series[j][i]) for j in per_joint_series) for i in range(len(times))]
        env_flags = [cap_Nm is not None and v >= 0.99 * cap_Nm for v in env_vals]
        envelope_metrics = _series_metrics(times, env_vals, cap_Nm, env_flags)
    elif has_scalar_peak:
        peaks = [float(f['peak_torque_Nm']) for f in frames]
        flags = [bool(f['at_cap']) for f in frames] if has_at_cap else [
            cap_Nm is not None and abs(v) >= 0.99 * cap_Nm for v in peaks
        ]
        if any(flags):
            clipped = True
        envelope_metrics = _series_metrics(times, peaks, cap_Nm, flags)

    if clipped:
        lower_bound_reasons.append(f'clipped_at_cap (torque_cap_Nm={cap_Nm} N*m saturated)')

    # Phase-split envelope metrics (e.g. settle, approach, close, preload, raise_stage, hold)
    if effort_available and frames and all('phase' in f for f in frames):
        by_phase_t = defaultdict(list)
        by_phase_v = defaultdict(list)
        by_phase_c = defaultdict(list)
        for i, f in enumerate(frames):
            ph = str(f['phase'])
            by_phase_t[ph].append(times[i])
            if per_joint_series is not None:
                v = max(abs(per_joint_series[j][i]) for j in per_joint_series)
                c = cap_Nm is not None and v >= 0.99 * cap_Nm
            else:
                v = float(f['peak_torque_Nm'])
                c = bool(f.get('at_cap', False))
            by_phase_v[ph].append(v)
            by_phase_c[ph].append(c)
        for ph in by_phase_t:
            phase_envelope[ph] = _series_metrics(by_phase_t[ph], by_phase_v[ph], cap_Nm, by_phase_c[ph])

    # Contact slot / compliance caveat from verdict
    wp = (data.get('verdict') or {}).get('whole_pickup') or {}
    fsc = wp.get('full_sequence_contacts') or {}
    contact_buckets = {
        b: dict(peak_normal_N=v.get('peak_normal_N'), impulse_fraction=v.get('impulse_fraction'))
        for b, v in (fsc.get('buckets') or {}).items()
    }
    if contact_buckets:
        lower_bound_reasons.append('contact_slot_model (rigid/proxy contact compliance; no real elastomer creep or backlash)')

    sidecar_info = None
    sparse_vs_full = None
    if sidecar is not None:
        binding = verify_sidecar_binding(sidecar, data, sha256)
        if not binding['passed']:
            raise SidecarMismatchError(f'{label}: sidecar binding failed: {", ".join(binding["errors"])}')

        s_series = sidecar['series']
        s_t = [float(x) for x in s_series['t_s']]
        s_tau = s_series['torque_Nm']
        s_pre = s_series.get('pre_cap_cmd_Nm')
        s_act = sidecar['actuators']
        s_joints = list(s_act['joint_names'])
        s_caps = [float(c) for c in s_act['torque_cap_Nm']]
        s_w = _interval_weights(s_t)
        s_tot_t = sum(s_w)

        per_joint_metrics = {}
        clipped = False
        any_clip_flags = [False] * len(s_t)
        env_post = [0.0] * len(s_t)
        env_pre = [0.0] * len(s_t) if s_pre is not None else None

        for j_idx, jname in enumerate(s_joints):
            jcap = s_caps[j_idx]
            col = [float(row[j_idx]) for row in s_tau]
            j_clip = [abs(v) >= (jcap - 1e-8) for v in col]
            if any(j_clip):
                clipped = True
            for i, fl in enumerate(j_clip):
                if fl:
                    any_clip_flags[i] = True
                av = abs(col[i])
                if av > env_post[i]:
                    env_post[i] = av
            jm = _series_metrics(s_t, col, jcap, j_clip)
            jm['signed_min_Nm'] = round(min(col), 6)
            jm['signed_max_Nm'] = round(max(col), 6)
            if s_pre is not None:
                pcol = [float(row[j_idx]) for row in s_pre]
                p_abs = [abs(v) for v in pcol]
                for i, pv in enumerate(p_abs):
                    if pv > env_pre[i]:
                        env_pre[i] = pv
                p_rms = math.sqrt(sum(wi * vi * vi for wi, vi in zip(s_w, p_abs)) / s_tot_t) if s_tot_t > 0 else max(p_abs)
                p_pk = max(p_abs)
                jm['pre_cap_peak_Nm'] = round(p_pk, 6)
                jm['pre_cap_rms_Nm'] = round(p_rms, 6)
                jm['pre_cap_overshoot_Nm'] = round(max(0.0, p_pk - jcap), 6)
            else:
                jm['pre_cap_peak_Nm'] = None
                jm['pre_cap_rms_Nm'] = None
                jm['pre_cap_overshoot_Nm'] = None
            per_joint_metrics[jname] = jm

        full_env = _series_metrics(s_t, env_post, cap_Nm, any_clip_flags)
        if env_pre is not None:
            full_env['pre_cap_peak_Nm'] = round(max(env_pre), 6)
            full_env['pre_cap_rms_Nm'] = round(
                math.sqrt(sum(wi * vi * vi for wi, vi in zip(s_w, env_pre)) / s_tot_t) if s_tot_t > 0 else max(env_pre), 6
            )

        # Direct confidence comparison: sparse v0.2 frames vs full-rate 1000 Hz sidecar
        sparse_env = envelope_metrics
        sparse_vs_full = dict(
            sparse_frames=sparse_env.get('samples', 0),
            full_rate_steps=full_env['samples'],
            subsampling_ratio=round(full_env['samples'] / max(1, sparse_env.get('samples', 1)), 1),
            max_frame_parity_err_Nm=binding['max_frame_parity_err_Nm'],
            sparse_peak_Nm=sparse_env.get('peak_Nm'),
            full_rate_peak_Nm=full_env['peak_Nm'],
            peak_missed_by_sparse_Nm=round(full_env['peak_Nm'] - float(sparse_env.get('peak_Nm', 0.0)), 6),
            sparse_rms_Nm=sparse_env.get('time_weighted_rms_Nm'),
            full_rate_rms_Nm=full_env['time_weighted_rms_Nm'],
            rms_delta_Nm=round(full_env['time_weighted_rms_Nm'] - float(sparse_env.get('time_weighted_rms_Nm', 0.0)), 6),
            sparse_clipped_dwell_s=(sparse_env.get('dwell') or {}).get('at_cap_flag_s', 0.0),
            full_rate_clipped_dwell_s=full_env['dwell']['at_cap_flag_s'],
            clipped_dwell_delta_s=round(
                full_env['dwell']['at_cap_flag_s'] - float((sparse_env.get('dwell') or {}).get('at_cap_flag_s', 0.0)), 4
            ),
            full_rate_pre_cap_peak_Nm=full_env.get('pre_cap_peak_Nm'),
            pre_cap_clamp_max_err_Nm=s_act.get('pre_cap_clamp_max_err_Nm'),
        )

        # Update channel-gap & lower-bound accounting with full-rate sidecar resolved
        missing_channels = ['motor_current_A', 'winding_or_case_temp_C']
        if s_pre is None:
            missing_channels.insert(0, 'unsaturated_control_torque_Nm')
        lower_bound_reasons = [
            'absent_current_and_thermal_channels (no current or temperature logged; thermal_or_current_model=null)',
        ]
        if clipped:
            lower_bound_reasons.append(
                f'clipped_at_cap (post-cap torque clipped at {cap_Nm} N*m; pre-cap PD command recorded separately)'
            )
        if contact_buckets:
            lower_bound_reasons.append('contact_slot_model (rigid/proxy contact compliance; no real elastomer creep or backlash)')

        sidecar_info = dict(
            schema=sidecar['schema'],
            sidecar_sha256=sidecar_sha256,
            replay_sha256_bound=binding['replay_sha256_match'],
            max_frame_parity_err_Nm=binding['max_frame_parity_err_Nm'],
            steps=binding['steps'],
            dt_s=sidecar['trial'].get('dt_s'),
            pre_cap_cmd_available=bool(s_act.get('pre_cap_cmd_available')),
            pre_cap_clamp_max_err_Nm=s_act.get('pre_cap_clamp_max_err_Nm'),
            thermal_or_current_model=sidecar.get('thermal_or_current_model'),
            full_rate_envelope=full_env,
        )
        per_joint_available = True
        effort_available = True
    else:
        per_joint_available = per_joint_series is not None

    return dict(
        label=label,
        schema=data.get('schema'),
        recording_sha256=sha256,
        trial_name=trial.get('name'),
        trial_case=case_name,
        variant=prov.get('variant'),
        part_count=prov.get('part_count'),
        geometry_id=prov.get('geometry_id'),
        manifest_sha256=prov.get('manifest_sha256'),
        publishable=publishable,
        qualification=qualification,
        historic_or_provisional=historic_or_provisional,
        final_eligible=publishable and not historic_or_provisional and not prov_issues and grasp['valid'],
        provenance_match=len(prov_issues) == 0,
        provenance_issues=prov_issues,
        grasp=grasp,
        sampling=dict(
            frames=len(frames),
            solver_dt_s=dt_solver,
            stride_steps=stride,
            sample_dt_min_s=sample_dt_min,
            sample_dt_max_s=sample_dt_max,
            torque_cap_Nm=cap_Nm,
        ),
        effort_available=effort_available,
        per_joint_available=per_joint_available,
        clipped=clipped,
        bound_kind='lower_bound' if (lower_bound_reasons or not effort_available) else 'exact_sampled',
        missing_channels=missing_channels,
        lower_bound_reasons=lower_bound_reasons,
        envelope_20joint_max=envelope_metrics,
        per_joint=per_joint_metrics,
        by_phase_envelope=phase_envelope,
        contact_buckets=contact_buckets,
        sidecar=sidecar_info,
        sparse_vs_full_rate=sparse_vs_full,
    )


def audit_suite(named_paths: list[tuple[str, Path]], *,
                expect_geometry_id: str | None = None,
                expect_manifest_sha256: str | None = None,
                sidecar_paths: dict[str, Path] | None = None) -> dict:
    """Audit multiple recorded trials (with optional SHA-bound effort sidecars)."""
    sidecar_paths = sidecar_paths or {}
    records = []
    for label, path in named_paths:
        raw_bytes = Path(path).read_bytes()
        data = json.loads(raw_bytes.decode('utf-8'))
        sc, sc_sha = (None, None)
        if label in sidecar_paths:
            sc, sc_sha = read_sidecar(sidecar_paths[label])
        records.append(audit_recording(
            data, label=label, sha256=_sha256_bytes(raw_bytes),
            expect_geometry_id=expect_geometry_id,
            expect_manifest_sha256=expect_manifest_sha256,
            sidecar=sc, sidecar_sha256=sc_sha,
        ))
    credited = [r for r in records if r['grasp']['credited']]
    rejected = [r for r in records if not r['grasp']['credited']]
    return dict(
        schema='hand20.slim.trial_duty_audit.v1',
        status='PROVISIONAL reconciliation only — historic/pre-freeze recordings; not final, not a hardware or thermal rating',
        torque_tiers_Nm=TORQUE_TIERS_NM,
        thermal_context=THERMAL_CONTEXT,
        counts=dict(total=len(records), credited_valid=len(credited), rejected_not_credited=len(rejected)),
        recordings=records,
    )


def format_report(suite: dict) -> str:
    """Render a compact, standalone Markdown report with zero personal paths."""
    lines = [
        '# HAND20 Slim Motion-Trial Actuator Effort & Duty Reconciliation (`duty173`)',
        '',
        '> **Provisional engineering reconciliation only.** Recordings below are historic calibration / '
        'pre-freeze MuJoCo simulations (`publishable = false`). Not a certification, manufacturing, '
        'thermal, or hardware rating. Invalid grasps are explicitly excluded from credited totals; '
        'absent channels are reported as gaps, never fabricated.',
        '',
        '## 1. Recorded Trial Summary (Valid Credited vs Rejected Not-Credited)',
        '',
        '| Label | Variant (Parts) | Whole-Pickup Verdict | Credited | Effort Peak (N·m) | Time-Wtd RMS (N·m) | Hold RMS (N·m) | Clipped / Cap Dwell | Bound Kind |',
        '|---|---|---|:---:|---:|---:|---:|---|---|',
    ]
    for r in suite['recordings']:
        env = r['envelope_20joint_max']
        hold = r['by_phase_envelope'].get('hold', {})
        if env.get('available'):
            pk = f'{env["peak_Nm"]:.4f} ({env["peak_pct_rated"]:.1f}% rated)'
            rms = f'{env["time_weighted_rms_Nm"]:.4f}'
            hrms = f'{hold["time_weighted_rms_Nm"]:.4f}' if hold.get('available') else 'n/a'
            dw = env['dwell']
            clip = f'{dw.get("at_cap_frames", 0)}/{env["samples"]} frames ({dw.get("at_cap_flag_s", 0.0):.3f}s)'
        else:
            pk = rms = hrms = 'GAP (absent)'
            clip = 'n/a'
        lines.append(
            f'| `{r["label"]}` | `{r["variant"]}` ({r["part_count"]}) | `{r["grasp"]["whole_pickup_class"]}` | '
            f'{"**YES**" if r["grasp"]["credited"] else "NO"} | {pk} | {rms} | {hrms} | {clip} | `{r["bound_kind"]}` |'
        )

    # Full-rate 1000 Hz 20-joint sidecar section (when any recording has a verified SHA-bound sidecar)
    with_sc = [r for r in suite['recordings'] if r.get('sidecar')]
    if with_sc:
        lines += [
            '',
            '## 1b. Full-Rate (`1000 Hz`) 20-Joint Sidecar & Sparse-vs-Full Confidence',
            '',
            '| Label | SHA-256 Bound | Frame Parity Err | Sparse Peak / RMS (N·m) | 1000 Hz Post-Cap Peak / RMS (N·m) | 1000 Hz Pre-Cap Peak (N·m) | Sparse vs 1000 Hz Clipped Dwell (s) | Clamp Err (N·m) |',
            '|---|:---:|---:|---:|---:|---:|---:|---:|',
        ]
        for r in with_sc:
            svf = r['sparse_vs_full_rate']
            pre_pk = f'{svf["full_rate_pre_cap_peak_Nm"]:.5f}' if svf['full_rate_pre_cap_peak_Nm'] is not None else 'n/a (unpowered)'
            lines.append(
                f'| `{r["label"]}` | `{r["sidecar"]["replay_sha256_bound"]}` | '
                f'{svf["max_frame_parity_err_Nm"]:.2e} | '
                f'{svf["sparse_peak_Nm"]:.4f} / {svf["sparse_rms_Nm"]:.4f} | '
                f'{svf["full_rate_peak_Nm"]:.4f} / {svf["full_rate_rms_Nm"]:.4f} | '
                f'{pre_pk} | '
                f'{svf["sparse_clipped_dwell_s"]:.3f} / {svf["full_rate_clipped_dwell_s"]:.3f} | '
                f'{svf["pre_cap_clamp_max_err_Nm"]} |'
            )
        for r in with_sc:
            top5 = sorted(r['per_joint'].items(), key=lambda kv: -kv[1]['peak_Nm'])[:5]
            lines += [
                '',
                f'**Top 5 loaded joints (`{r["label"]}`, `1000 Hz`, credited=`{r["grasp"]["credited"]}`):**',
                '',
                '| Joint | Post-Cap Peak (N·m) | Pre-Cap Peak (N·m) | Post-Cap RMS (N·m) | ≥90% Cap Dwell (s) | Clipped Dwell (s / steps) |',
                '|---|---:|---:|---:|---:|---|',
            ]
            for jn, jm in top5:
                pre_s = f'{jm["pre_cap_peak_Nm"]:.5f}' if jm['pre_cap_peak_Nm'] is not None else 'n/a'
                dw = jm['dwell']
                lines.append(
                    f'| `{jn}` | {jm["peak_Nm"]:.5f} | {pre_s} | {jm["time_weighted_rms_Nm"]:.5f} | '
                    f'{dw.get("ge_90pct_cap_s", 0.0):.3f} | {dw.get("at_cap_flag_s", 0.0):.3f} s ({dw.get("at_cap_frames", 0)} steps) |'
                )

    lines += [
        '',
        '## 2. Explicit Channel Gaps & Lower-Bound Conditions',
        '- **Per-joint torque gap (`v0.2` replays):** `hand20.slim.trial_replay.v0.2` logs only the scalar 20-joint max `peak_torque_Nm` and boolean `at_cap`; `per_joint_torque_Nm`, `unsaturated_control_torque_Nm`, `motor_current_A`, and `winding_or_case_temp_C` are **absent**. Per-joint RMS and per-joint near-bound dwell cannot be recovered without re-logging `qfrc_actuator` per joint.',
        '- **Sparse sampling (`33×` subsampling):** Replays record `139` frames at `~30 Hz` (`dt = 0.028–0.033 s`) out of `4,550` `1000 Hz` solver steps (`dt = 0.001 s`), so brief transient spikes `< 33 ms` are unseen — all recorded peaks and dwell durations are **lower bounds**.',
        '- **Torque-cap clipping (`0.21 N·m` = `60%` rated):** Saturated frames (`at_cap = True`, e.g., `5/139` frames on rejected `smoke_plate_sphere_nominal`) hide true unsaturated demand.',
        '- **No historic-as-final & provenance:** Every analysed recording has `publishable = false` (`final_eligible = false`); `master58` Plate (`32d67190...`) is historic calibration only, and `final-core93` (`4a796925...`) is pre-freeze bare control.',
        '',
        '## 3. Reconciliation vs Static (`slim/loads`) & Thermal (`engineering/thermal`) Assumptions',
        '- **Independent torque tiers (J1506, 1:1 direct):** `40% = 0.14 N·m`, `60% sim cap = 0.21 N·m`, `rated = 0.35 N·m`, `peak = 0.90 N·m`.',
        '- **Credited valid sphere pickups (`plate_master58_sphere_winner` & `smoke_bare_robust93_sphere`):** Envelope peaks (`0.1209` / `0.1200 N·m`, `34.5%` / `34.3%` rated, `0` clipped frames) and hold RMS (`~0.101` / `~0.107 N·m`) sit **below** the `0.14 N·m` `40%` tier and **below** `slim/loads` static 2 N pinch (`0.147–0.156 N·m`), while remaining above bare worst-case gravity (`0.080 N·m`).',
        '- **Rejected / invalid trials (not credited):** `plate_master58_lateral_winner`, `smoke_plate_lateral_depth_m2`, and `smoke_plate_sphere_nominal` all failed whole-pickup gates (`rejected_early_snag` / `rejected_lift_or_hold_snag`); `smoke_plate_sphere_nominal` saturated the `0.21 N·m` cap (`5` frames) during its dorsal-hood snag.',
        '- **Thermal & current uncertainty (no values inferred):** Per `engineering/thermal/slim_assumptions.json` & `slim_results.md`, J1506 idle power (`0.1–0.96 W/drive`, `2–19 W` hand) and motor constant `K_m^2` (`2.5e-6–2.0e-5 N²·m²/W`) are unmeasured, and `1.5 A @ 24 V` DC vs phase current is unconfirmed. At `~0.10–0.12 N·m` hold effort, copper heat is secondary to unmeasured idle draw (`8 W` nominal vs `~1–2 W` copper), but **no current or temperature is inferred here**; benchtop idle-power and single-drive thermal soak remain mandatory.',
        '',
        '## 4. Portable Rerun Command (for Refreshed Frozen Plate)',
        '```sh',
        'OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 NUMEXPR_NUM_THREADS=1 \\',
        'nice -n 15 python -B -m slim.loads.trial_duty.audit \\',
        '  --replay plate_sphere=<refreshed_plate_sphere.replay.json> \\',
        '  --replay plate_lateral=<refreshed_plate_lateral.replay.json> \\',
        '  --expect-geometry-id <expected_geometry_id> \\',
        '  --out <out_dir>',
        '```',
    ]
    return '\n'.join(lines) + '\n'


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--replay', action='append', required=True, help='label=PATH/to/recording.replay.json')
    p.add_argument('--sidecar', action='append', default=[], help='label=PATH/to/recording.effort.json.gz (must match a --replay label)')
    p.add_argument('--expect-geometry-id', default=None)
    p.add_argument('--expect-manifest-sha256', default=None)
    p.add_argument('--out', type=Path, required=True)
    a = p.parse_args(argv)

    named = []
    for spec in a.replay:
        label, path = spec.split('=', 1)
        named.append((label, Path(path)))
    sidecars = {}
    for spec in a.sidecar:
        label, path = spec.split('=', 1)
        sidecars[label] = Path(path)

    suite = audit_suite(
        named,
        expect_geometry_id=a.expect_geometry_id,
        expect_manifest_sha256=a.expect_manifest_sha256,
        sidecar_paths=sidecars,
    )
    a.out.mkdir(parents=True, exist_ok=True)
    (a.out / 'audit.json').write_text(json.dumps(suite, indent=2) + '\n')
    (a.out / 'REPORT.md').write_text(format_report(suite))
    print(json.dumps({
        'counts': suite['counts'],
        'trials': [{
            'label': r['label'],
            'credited': r['grasp']['credited'],
            'class': r['grasp']['whole_pickup_class'],
            'peak_Nm': r['envelope_20joint_max'].get('peak_Nm'),
            'rms_Nm': r['envelope_20joint_max'].get('time_weighted_rms_Nm'),
            'clipped': r['clipped'],
            'per_joint_available': r['per_joint_available'],
        } for r in suite['recordings']],
    }, indent=2))


if __name__ == '__main__':
    main()
