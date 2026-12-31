"""Portable PC-only 3D C3D10 FEA comparison for little_pip_link baseline vs local metal pad.

Supports two strictly separated provenance modes:
  1. External STEP triple (recommended for new candidate CAD, e.g. R1.24, TOP=1.75, R0.50 corner):
       OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 NUMEXPR_NUM_THREADS=1 \
       nice -n 15 taskset -c 2 python -u -B -m engineering.small_taps.stress.pc_fea \
         --step-plain <plain.step> --step-rounded <rounded.step> --step-sharp <sharp.step> \
         --pad-r 1.24 --pad-top 1.75 --pad-corner-r 0.50 \
         --h 0.32 0.22 0.18 --out <out_dir>
  2. Legacy procedural variants (`83657505`, PAD_R=1.70, FILLET=1.00, TOP=2.05 — NOT valid for
     the new R1.24/X=1.75 candidate):
       ... -m engineering.small_taps.stress.pc_fea \
         --variants baseline padded_sharp padded_r03_step padded_r05_step \
         --h 0.32 0.22 0.18 --out <out_dir>

Reuses `engineering/fea/{fem,crosscheck,geometry,loads,study}.py` and
`engineering/fea/materials.json` verbatim (exact rotor-flange bed springs + rigid-body ear
load transfer + 6-DOF force/moment equilibrium check). Zero `trimesh` import (runs cleanly
in Linux `root-fea/env`). Zero host paths are written into output JSON.

Research study only — NOT a safety certification, manufacturing, or hardware rating.
"""
from __future__ import annotations

import argparse
import hashlib
import importlib.util
import json
from math import hypot, sqrt
from pathlib import Path
from time import monotonic

import cadquery as cq
import numpy as np

from engineering.fea import crosscheck, fem, geometry as G, loads as L, study as FSTUDY
from slim import links, profile as P
from slim.architecture import stack

JOINT, NEXT = 'little_pip', 'little_dip'
SPAN = float(P.lengths('little')[1])
Y_TAP, Z_TAP = links._cheek_fixings(JOINT, NEXT)
END = SPAN - links.GAP
SEAT, ENTRY = float(stack.SEAT_FRONT), float(stack.SEAT_BACK)

# Legacy stress186 procedural parameters (83657505) — distinct from R1.24 / TOP=1.75 / R0.50 STEP candidate.
LEGACY_PAD_R, LEGACY_FILLET, LEGACY_TOP = 1.70, 1.00, 2.05
CANDIDATE_PAD_R, CANDIDATE_TOP, CANDIDATE_CORNER_R = 1.24, 1.75, 0.50

J1506_RATED_NM = 0.35
J1506_PEAK_NM = 0.90


def has_pc_fea_tools() -> tuple[bool, list[str]]:
    missing = [m for m in ('gmsh', 'pypardiso') if importlib.util.find_spec(m) is None]
    return len(missing) == 0, missing


def peak_rss_gib() -> float:
    try:
        for line in Path('/proc/self/status').read_text().splitlines():
            if line.startswith('VmHWM:'):
                return round(int(line.split()[1]) / (1024.0 * 1024.0), 3)
    except Exception:
        pass
    return -1.0


def file_sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def load_material(mat_key: str) -> dict:
    mat_path = Path(FSTUDY.__file__).resolve().parent / 'materials.json'
    raw = json.loads(mat_path.read_text(encoding='utf-8'))
    prop = dict(raw['materials'][mat_key])
    prop['key'] = mat_key
    prop['materials_json_sha256'] = file_sha256(mat_path)
    return prop


def _extract_single_solid(shape: cq.Shape | cq.Workplane, label: str) -> cq.Shape:
    obj = shape.val() if isinstance(shape, cq.Workplane) else shape
    solids = obj.Solids() if hasattr(obj, 'Solids') else [obj]
    if len(solids) != 1:
        raise ValueError(f'{label}: expected exactly 1 solid in STEP, found {len(solids)}')
    sol = solids[0]
    if not sol.isValid() or float(sol.Volume()) <= 0.0:
        raise ValueError(f'{label}: imported STEP solid is invalid or non-positive volume')
    return sol


def validate_step_alignment(shape: cq.Shape, baseline: cq.Shape, label: str, tol_mm: float = 0.25) -> dict:
    """Verify imported STEP sits in the exact anchored `little_pip_link` part frame.

    Checks root/seat/span bounding-box anchors against the published baseline so
    `FSTUDY.picks(G.BASE)[0]` (rotor land) and `crosscheck._ear_picker(JOINT, NEXT)`
    (distal stator ears) bind to the true physical faces without silent mis-picking.
    """
    bb = shape.BoundingBox()
    ref = baseline.BoundingBox()
    checks = {
        'xmin': (bb.xmin, ref.xmin, tol_mm),
        'xmax': (bb.xmax, ref.xmax, tol_mm),
        'ymin': (bb.ymin, ref.ymin, tol_mm),
        'ymax': (bb.ymax, ref.ymax, tol_mm),
        'zmin': (bb.zmin, ref.zmin, 1.5),
        'zmax': (bb.zmax, ref.zmax, 1.5),
    }
    bad = [
        f'{k}: got {got:.3f} vs ref {exp:.3f} (tol {tol:.2f})'
        for k, (got, exp, tol) in checks.items()
        if abs(got - exp) > tol
    ]
    if bad:
        raise ValueError(f'{label}: STEP coordinate frame is not anchored to {JOINT} part frame: ' + '; '.join(bad))
    return dict(
        xmin=round(bb.xmin, 4), xmax=round(bb.xmax, 4),
        ymin=round(bb.ymin, 4), ymax=round(bb.ymax, 4),
        zmin=round(bb.zmin, 4), zmax=round(bb.zmax, 4),
    )


def load_step_variant(path: Path, label: str, baseline: cq.Shape) -> tuple[cq.Shape, dict]:
    """Import, validate, and SHA-256 hash an external STEP solid in anchored part coordinates."""
    if not path.is_file():
        raise FileNotFoundError(f'{label}: STEP file not found: {path.name}')
    sha = file_sha256(path)
    raw = cq.importers.importStep(str(path))
    sol = _extract_single_solid(raw, label)
    bbox = validate_step_alignment(sol, baseline, label)
    info = dict(
        variant=label,
        filename=path.name,
        step_sha256=sha,
        cad_volume_mm3=round(float(sol.Volume()), 4),
        bbox_mm=bbox,
        anchored_frame_verified=True,
    )
    return sol, info


def pad_outline(r: float = LEGACY_PAD_R, f: float = LEGACY_FILLET, z0: float = Z_TAP, back: float = 0.30):
    """Exact in-memory legacy pad YZ outline from little_wall (commit 83657505)."""
    c = END + f - Y_TAP
    w = sqrt((r + f) ** 2 - c ** 2)
    ty, tz = Y_TAP + c * r / (r + f), w * r / (r + f)
    uy, uz = Y_TAP + c, w
    n = hypot(ty - uy + (END - uy), tz - uz)
    my, mz = uy + f * (ty - uy + END - uy) / n, uz + f * (tz - uz) / n
    w0 = cq.Workplane('YZ', origin=(SEAT, 0, 0)).moveTo(END - back, z0 - w).lineTo(END, z0 - w)
    return (w0.threePointArc((my, z0 - mz), (ty, z0 - tz))
            .threePointArc((Y_TAP + r, z0), (ty, z0 + tz))
            .threePointArc((my, z0 + mz), (END, z0 + w))
            .lineTo(END - back, z0 + w).close())


def build_variant_solid(variant: str) -> tuple[cq.Shape, dict]:
    """Build legacy procedural baseline/padded variants (83657505, TOP=2.05) in-memory."""
    base, target, mat_key, cad_mat, fillets = crosscheck.published(JOINT)
    meta = dict(target=target, mat_key=mat_key, cad_material=cad_mat, published_fillets=fillets)
    if variant == 'baseline':
        return base, meta
    pads = [pad_outline(z0=s * Z_TAP).extrude(LEGACY_TOP - SEAT).val() for s in (-1, 1)]
    holes = [stack.axial(ENTRY - 0.1, ENTRY + links.TAP_DEPTH, 0.8, Y_TAP, s * Z_TAP) for s in (-1, 1)]
    padded = links._solid(base.fuse(*pads).cut(*holes))
    if variant == 'padded_sharp':
        return padded, meta
    if variant in ('padded_r03_step', 'padded_r05_step'):
        rf = 0.30 if variant == 'padded_r03_step' else 0.50
        edges = [
            e for e in padded.Edges()
            if e.geomType() == 'LINE' and abs(e.Center().x - LEGACY_TOP) < 0.02
            and abs(e.Center().y - END) < 0.05 and e.Length() > 0.5
        ]
        if not edges:
            raise ValueError(f'No sharp X={LEGACY_TOP} step edges found to fillet')
        # Boolean concave cove prism (avoids OCCT edge-fillet tangent slivers that fail Gmsh 1D loop)
        d = rf * (1.0 - 1.0 / sqrt(2.0))
        coves = []
        for e in edges:
            bb = e.BoundingBox()
            z0, z1 = bb.zmin + 0.05, bb.zmax - 0.05
            cove = (
                cq.Workplane('XY', origin=(0, 0, z0))
                .moveTo(LEGACY_TOP - 0.05, END + 0.05)
                .lineTo(LEGACY_TOP + rf, END + 0.05)
                .lineTo(LEGACY_TOP + rf, END)
                .threePointArc((LEGACY_TOP + d, END - d), (LEGACY_TOP, END - rf))
                .lineTo(LEGACY_TOP - 0.05, END - rf)
                .close()
                .extrude(z1 - z0)
                .val()
            )
            coves.append(cove)
        sol = padded.fuse(*coves).clean()
        if not sol.isValid():
            raise ValueError(f'Filleted solid invalid for R={rf}')
        return sol, meta
    raise ValueError(f'Unknown procedural variant {variant!r}')


def j1506_envelopes() -> dict:
    """Applicable J1506-limited use loads (0.35 N*m) and separate overload (0.90 N*m)."""
    q = P.pose('neutral')
    tip_w = P.tips(q)['little']
    out = {}
    for jname, axis, role in (
        ('little_spread', 'side', 'use_load_ceiling_side_X'),
        ('little_mcp', 'press', 'use_load_ceiling_press_Z'),
        ('little_pip', 'press', 'isolated_pip_exceeds_mcp_cap'),
    ):
        inv = np.linalg.inv(P.drive_frame(jname, q))
        tip_l = (inv @ [*tip_w, 1.0])[:3]
        lever = float(abs(tip_l[1]))
        out[jname] = dict(
            axis=axis, role=role, lever_mm=round(lever, 3),
            rated_N=round(J1506_RATED_NM / (lever / 1000.0), 3),
            peak_overload_N=round(J1506_PEAK_NM / (lever / 1000.0), 3),
        )
    return out


def pad_and_root_regions(
    xyz: np.ndarray,
    fillets: dict,
    *,
    pad_top_x: float = CANDIDATE_TOP,
    pad_r: float = CANDIDATE_PAD_R,
) -> dict[str, np.ndarray]:
    """Partition nodes into published root regions + separate seat-face X=0.75 + pad step/blend/tap regions."""
    reg = FSTUDY.regions(xyz, G.BASE)
    strip = tuple(fillets['arm_strip_z'])
    x, y, z = xyz[:, 0], xyz[:, 1], xyz[:, 2]
    az = np.abs(z)
    palmar_runout = (
        (x > 9.35) & (x < 10.02)
        & (y > 7.95) & (y < fillets['runout_y_max'] + 0.5)
        & (z < strip[0] + 0.3)
    )
    return {
        'arm_fillet': reg['arm_fillet'] | palmar_runout,
        'land_fillet': reg['land_fillet'],
        'neck_front': reg['neck_front'],
        'screw_recess': reg['screw_recess'],
        # Separate seat-face X=0.75 (SEAT) transition zone (distinct from pad_x_step_zone at X=pad_top_x)
        'seat_face_x075': (
            (np.abs(x - SEAT) <= 0.35)
            & (y >= END - 0.80) & (y <= SPAN - 3.0)
            & (az >= 2.0) & (az <= 6.8)
        ),
        'pad_x_step_zone': (
            (np.abs(x - pad_top_x) <= 0.55) & (np.abs(y - END) <= 0.55)
            & (az >= 2.0) & (az <= 6.8)
        ),
        'pad_yz_blend': (
            (y >= END - 0.6) & (y <= END + 0.8)
            & (x >= SEAT) & (x <= pad_top_x - 0.20)
            & (az >= 2.2) & (az <= 6.5)
        ),
        'pad_tap_ligament': (
            (np.hypot(y - Y_TAP, az - Z_TAP) <= pad_r + 0.20)
            & (x >= ENTRY - 0.05) & (x <= pad_top_x + 0.05)
        ),
        'seat_web': (y >= END + 0.85) & (y <= SPAN - 3.0),
        'far_rest_y_gt_9p5': y > 9.5,
    }


def make_size_fn(
    h: float,
    fillets: dict,
    *,
    pad_top_x: float = CANDIDATE_TOP,
    pad_r: float = CANDIDATE_PAD_R,
):
    """Focused local refinement around root fillets, seat-face X=0.75, and pad step/tap zone (< 8 GiB RAM)."""
    near_root = FSTUDY.size(G.BASE, h)
    strip = tuple(fillets['arm_strip_z'])
    rbox = (8.0, fillets['runout_y_max'] + 0.3, fillets['runout_z_min'] - 0.1, strip[0] + 0.2)

    def sz(x: float, y: float, z: float) -> float:
        s = near_root(x, y, z) if y < 10.0 else max(near_root(x, y, z), min(1.2, 4.5 * h))
        dx = max(9.45 - x, x - 9.95, 0.0)
        dy = max(rbox[0] - y, y - rbox[1], 0.0)
        dz = max(rbox[2] - z, z - rbox[3], 0.0)
        s = min(s, 0.75 * h + 0.40 * (dx * dx + dy * dy + dz * dz) ** 0.5)

        # Pad / tap ligament / YZ blend local refinement
        az = abs(z)
        pdx = max(ENTRY - x, x - (pad_top_x + 0.25), 0.0)
        pdy = max((Y_TAP - pad_r) - y, y - (END + 0.60), 0.0)
        pdz = max(2.4 - az, az - 6.4, 0.0)
        dp = (pdx * pdx + pdy * pdy + pdz * pdz) ** 0.5
        s = min(s, h + 0.45 * dp)

        # Extra fine along the X=pad_top_x..pad_top_x+0.50, Y=END step/root edge (covers X=1.75, 1.80, 2.25)
        sdx = max(pad_top_x - x, x - (pad_top_x + 0.50), 0.0)
        sdy = abs(y - END)
        sdz = max(2.5 - az, az - 6.2, 0.0)
        ds = (sdx * sdx + sdy * sdy + sdz * sdz) ** 0.5
        s = min(s, 0.70 * h + 0.45 * ds)

        # Extra fine along the seat-face X=0.75 (SEAT) transition
        fdx = abs(x - SEAT)
        fdy = max((END - 0.6) - y, y - (END + 1.2), 0.0)
        fdz = max(2.4 - az, az - 6.4, 0.0)
        df = (fdx * fdx + fdy * fdy + fdz * fdz) ** 0.5
        s = min(s, 0.75 * h + 0.45 * df)
        return float(min(1.2, s))

    return sz


def profile_provenance() -> dict:
    """Record active slim profile SHA-256, little lengths, and neutral tip-in-drive vector.

    Any Option C profile change (e.g. little L3 +4.00 mm -> 25.455 mm) changes both `profile_sha256`
    and `tip_in_drive_neutral_mm` (moment-to-shear ratio), invalidating pre-C projected FEA results.
    """
    prof_path = Path(P.__file__).resolve().parent / 'architecture' / 'profile.json'
    p_press, _ = L.tip_in_drive(JOINT, 'press', 'neutral')
    p_side, _ = L.tip_in_drive(JOINT, 'side', 'neutral')
    return dict(
        profile_sha256=file_sha256(prof_path),
        little_lengths_mm=[round(float(x), 4) for x in P.lengths('little')],
        tip_in_drive_neutral_mm=dict(
            press=[round(float(x), 4) for x in p_press],
            side=[round(float(x), 4) for x in p_side],
        ),
    )


def spatial_scale_probes(
    xyz: np.ndarray,
    fillets: dict,
    *,
    pad_top_x: float = CANDIDATE_TOP,
    pad_r: float = CANDIDATE_PAD_R,
) -> dict[str, np.ndarray]:
    """Identical fixed-coordinate spatial-scale probe volumes for mesh-converged stress averaging.

    All masks use fixed physical coordinates shared identically across original, sharp, and R0.50 solids
    so volume-averaged stress (mean, RMS, P95, P99) can be compared without singular-peak distortion.
    """
    regs = pad_and_root_regions(xyz, fillets, pad_top_x=pad_top_x, pad_r=pad_r)
    x, y, z = xyz[:, 0], xyz[:, 1], xyz[:, 2]
    az = np.abs(z)
    d_step = np.hypot(x - pad_top_x, y - END)
    d_seat = np.hypot(x - SEAT, y - END)
    regs.update({
        'step_x175_r030': (d_step <= 0.30) & (az >= 3.10) & (az <= 5.60),
        'step_x175_r050': (d_step <= 0.50) & (az >= 3.10) & (az <= 5.60),
        'step_root_x180_225_box': (
            (x >= pad_top_x - 0.25) & (x <= pad_top_x + 0.60)
            & (y >= END - 0.50) & (y <= END + 0.50)
            & (az >= 3.10) & (az <= 5.60)
        ),
        'seat_x075_r030': (d_seat <= 0.30) & (az >= 2.50) & (az <= 6.20),
        'seat_x075_r050': (d_seat <= 0.50) & (az >= 2.50) & (az <= 6.20),
        'seat_x075_pad_box': (
            (np.abs(x - SEAT) <= 0.50)
            & (y >= END - 0.50) & (y <= END + 0.60)
            & (az >= 3.10) & (az <= 5.60)
        ),
        'tap_wall_past_seat': (
            (np.hypot(y - Y_TAP, az - Z_TAP) <= pad_r + 0.05)
            & (y >= END - 0.20)
            & (x >= SEAT) & (x <= pad_top_x)
        ),
    })
    return regs


def _weighted_quantile(vals: np.ndarray, weights: np.ndarray, q: float) -> float:
    order = np.argsort(vals)
    v = vals[order]
    w = weights[order]
    cw = np.cumsum(w)
    idx = int(np.searchsorted(cw, q * cw[-1]))
    return float(v[min(idx, len(v) - 1)])


def gauss_volume_averages(
    m: fem.Mesh,
    D: np.ndarray,
    u_cases: dict[str, np.ndarray],
    fillets: dict,
    *,
    pad_top_x: float,
    pad_r: float,
    chunk: int = 16000,
) -> dict[str, dict[str, dict]]:
    """Compute exact Gauss-point volume-weighted von Mises averages over fixed spatial regions."""
    ng = np.array([fem._tet_shape(g)[0] for g in fem.GAUSS])
    n_gp = len(m.tet) * 4
    gp_xyz = np.empty((n_gp, 3), dtype=np.float64)
    gp_w = np.empty(n_gp, dtype=np.float64)
    gp_vm = {ck: np.empty(n_gp, dtype=np.float64) for ck in u_cases}
    u_reshaped = {ck: u.reshape(-1, 3) for ck, u in u_cases.items()}

    pos = 0
    for i in range(0, len(m.tet), chunk):
        t = m.tet[i:i + chunk]
        X = m.xyz[t]
        g, det = fem._gradients(X)
        B = fem._strain_matrix(g)
        w = (det / 24.0).ravel()
        xg = np.einsum('ga,eai->egi', ng, X).reshape(-1, 3)
        m_len = len(w)
        gp_xyz[pos:pos + m_len] = xg
        gp_w[pos:pos + m_len] = w
        for ck, ur in u_reshaped.items():
            s = np.einsum('kl,egli,ei->egk', D, B, ur[t].reshape(len(t), 30), optimize=True)
            gp_vm[ck][pos:pos + m_len] = fem.von_mises(s).ravel()
        pos += m_len

    probes = spatial_scale_probes(gp_xyz, fillets, pad_top_x=pad_top_x, pad_r=pad_r)
    out = {ck: {} for ck in u_cases}
    for rk, mask in probes.items():
        if not mask.any():
            continue
        w_r = gp_w[mask]
        vol_r = float(w_r.sum())
        if vol_r <= 0.0:
            continue
        for ck in u_cases:
            v_r = gp_vm[ck][mask]
            mean_vm = float((w_r @ v_r) / vol_r)
            rms_vm = float(sqrt((w_r @ (v_r * v_r)) / vol_r))
            p95_vm = _weighted_quantile(v_r, w_r, 0.95)
            p99_vm = _weighted_quantile(v_r, w_r, 0.99)
            out[ck][rk] = dict(
                vol_mm3=round(vol_r, 4),
                gp_count=int(mask.sum()),
                vm_mean_MPa_per_N=round(mean_vm, 3),
                vm_rms_MPa_per_N=round(rms_vm, 3),
                vm_p95_MPa_per_N=round(p95_vm, 3),
                vm_p99_MPa_per_N=round(p99_vm, 3),
                vm_gauss_max_MPa_per_N=round(float(v_r.max()), 3),
            )
    return out


def check_candidate_provenance(
    result_doc: dict,
    expected_step_hashes: dict[str, str],
    *,
    expected_profile_sha256: str | None = None,
) -> dict:
    """Guard that forbids counting legacy stress186 or stale pre-C evidence for a new candidate.

    Raises ValueError if `geometry_source != 'external_step_triple'`, any expected STEP SHA-256
    is missing/mismatched, or `expected_profile_sha256` does not match `profile.profile_sha256`.
    """
    src = result_doc.get('geometry_source')
    if src != 'external_step_triple':
        raise ValueError(
            f'Refusing non-STEP evidence (geometry_source={src!r}): legacy stress186 procedural '
            'runs (PAD_R=1.70, TOP=2.05) cannot be counted for the new R1.24/X=1.75 STEP candidate.'
        )
    if expected_profile_sha256 is not None:
        got_prof = (result_doc.get('profile') or {}).get('profile_sha256')
        if got_prof != expected_profile_sha256:
            raise ValueError(
                f'Stale profile provenance (got {got_prof!r}, expected {expected_profile_sha256!r}): '
                'pre-C stress195 results are historical only and cannot be reused after Option C lever changes.'
            )
    got_steps = result_doc.get('input_steps') or {}
    for label, exp_sha in expected_step_hashes.items():
        if label not in got_steps:
            raise ValueError(f'Missing STEP variant {label!r} in FEA provenance')
        got_sha = got_steps[label].get('step_sha256')
        if got_sha != exp_sha:
            raise ValueError(f'STEP SHA-256 mismatch for {label!r}: got {got_sha}, expected {exp_sha}')
        if not got_steps[label].get('anchored_frame_verified'):
            raise ValueError(f'STEP variant {label!r} did not pass anchored frame verification')
    return dict(
        verified=True,
        geometry_source=src,
        profile_sha256=(result_doc.get('profile') or {}).get('profile_sha256'),
        checked_variants=sorted(expected_step_hashes.keys()),
    )


def solve_solid(
    variant: str,
    body: cq.Shape,
    meta: dict,
    h: float,
    *,
    pad_top_x: float,
    pad_r: float,
    step_info: dict | None = None,
    bed: float = 1.0,
) -> dict:
    t0 = monotonic()
    fillets = meta['published_fillets']
    mat = load_material(meta['mat_key'])
    D = fem.elasticity(mat['E_MPa'], mat['nu'])
    cad_vol = float(body.Volume())

    sz = make_size_fn(h, fillets, pad_top_x=pad_top_x, pad_r=pad_r)
    m = fem.mesh(body, sz, order=2, h_max=1.2, threads=1)
    t_mesh = monotonic()

    land = fem.Patch.pick(m, FSTUDY.picks(G.BASE)[0])
    end = fem.Patch.pick(m, crosscheck._ear_picker(JOINT, NEXT))
    K, mesh_vol = fem.stiffness(m, D)
    vol_err = abs(mesh_vol / cad_vol - 1.0)

    kt = 1.0 / (2.0 * (1.0 + FSTUDY.NU_304))
    bed_k = bed * FSTUDY.K_FLANGE * np.array([1.0, kt, kt])
    p_ref, _ = L.tip_in_drive(JOINT, 'press', 'neutral')

    A = K + land.springs(bed_k) + end.springs(crosscheck.EAR_K)
    A = fem.with_body(A, *end.rigid_body(crosscheck.EAR_K, p_ref))
    F = np.zeros((m.dofs + 6, 6))
    F[-6:, :] = FSTUDY.UNITS.T

    fac = fem.Factor(A)
    u_all, res = fac.solve(F)
    fac.close()
    body_motion, u_nodal = u_all[-6:, :], u_all[:-6, :]

    # Exact 6-DOF force + moment equilibrium check about p_ref
    bal = []
    for i in range(6):
        q_r = -land.displacement(u_nodal[:, i]) * bed_k
        got = np.concatenate([land.w @ q_r, (land.w[:, None] * np.cross(land.x - p_ref, q_r)).sum(0)])
        bal.append(got + FSTUDY.UNITS[i])
    balance_err = float(np.abs(np.array(bal) / np.array([1.0, 1.0, 1.0, 100.0, 100.0, 100.0])).max())

    unit_sig, unit_scat = [], []
    for i in range(6):
        si, di = fem.stress(m, D, u_nodal[:, i])
        unit_sig.append(si)
        unit_scat.append(di)
    unit_sig = np.array(unit_sig)
    unit_scat = np.array(unit_scat)

    regs = pad_and_root_regions(m.xyz, fillets, pad_top_x=pad_top_x, pad_r=pad_r)
    loads = {k: L.tip_in_drive(JOINT, k, 'neutral') for k in ('press', 'side')}
    u_case_map = {}
    w_case_map = {}
    for cname, (p_tip, n_dir) in loads.items():
        w = np.concatenate([1.0 * n_dir, np.cross(p_tip - p_ref, 1.0 * n_dir) / 100.0])
        w_case_map[cname] = w
        u_case_map[f'{cname}_1N'] = u_nodal @ w

    vol_avgs = gauss_volume_averages(m, D, u_case_map, fillets, pad_top_x=pad_top_x, pad_r=pad_r)

    cases = {}
    for cname in loads:
        ck = f'{cname}_1N'
        w = w_case_map[cname]
        s = np.tensordot(w, unit_sig, (0, 0))
        vm = fem.von_mises(s)
        sc = np.tensordot(np.abs(w), unit_scat, (0, 0))
        bm = body_motion @ w
        peaks, peak_locs, peak_scat = {}, {}, {}
        for rk, mask in regs.items():
            if mask.any():
                idx = int(np.argmax(vm[mask]))
                pts_m = m.xyz[mask]
                peaks[rk] = round(float(vm[mask][idx]), 3)
                peak_locs[rk] = [round(float(v), 2) for v in pts_m[idx]]
                peak_scat[rk] = round(float(sc[mask][idx]), 3)
        cases[ck] = dict(
            tip_disp_mm_per_N=round(float(np.linalg.norm(bm[:3])), 5),
            volume_averaged_MPa_per_N=vol_avgs[ck],
            singular_nodal_peaks_MPa_per_N=peaks,
            peaks_MPa_per_N=peaks,
            peak_xyz_mm=peak_locs,
            peak_scatter_MPa_per_N=peak_scat,
        )

    out = dict(
        variant=variant,
        h_mm=h,
        material=mat['key'],
        cad_material=meta['cad_material'],
        yield_MPa=float(mat['yield_MPa']),
        step_sha256=(step_info['step_sha256'] if step_info else None),
        step_filename=(step_info['filename'] if step_info else None),
        nodes=len(m.xyz),
        tets=len(m.tet),
        dofs=m.dofs,
        quality=m.quality,
        cad_volume_mm3=round(cad_vol, 3),
        mesh_volume_mm3=round(mesh_vol, 3),
        mesh_volume_err=round(float(vol_err), 6),
        land_area_mm2=round(float(land.w.sum()), 4),
        ear_patch_area_mm2=round(float(end.w.sum()), 4),
        relative_residual=float(f'{float(res.max()):.2e}'),
        force_moment_balance_err=float(f'{balance_err:.2e}'),
        peak_rss_gib=peak_rss_gib(),
        mesh_s=round(t_mesh - t0, 1),
        total_s=round(monotonic() - t0, 1),
        cases=cases,
    )
    print(
        f"{variant:16s} h={h:.2f} dofs={m.dofs:7d} rss={out['peak_rss_gib']:.2f}G "
        f"bal={balance_err:.1e} res={float(res.max()):.1e} "
        f"side(arm={cases['side_1N']['peaks_MPa_per_N'].get('arm_fillet', -1):5.2f}, "
        f"seat075={cases['side_1N']['peaks_MPa_per_N'].get('seat_face_x075', -1):5.2f}, "
        f"step={cases['side_1N']['peaks_MPa_per_N'].get('pad_x_step_zone', -1):5.2f}, "
        f"tap={cases['side_1N']['peaks_MPa_per_N'].get('pad_tap_ligament', -1):5.2f}) ({out['total_s']}s)",
        flush=True,
    )
    return out


def solve_variant(variant: str, h: float, bed: float = 1.0) -> dict:
    body, meta = build_variant_solid(variant)
    return solve_solid(variant, body, meta, h, pad_top_x=LEGACY_TOP, pad_r=LEGACY_PAD_R, bed=bed)


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--step-plain', type=Path, default=None, help='anchored plain baseline STEP')
    p.add_argument('--step-rounded', type=Path, default=None, help='anchored rounded-corner candidate STEP')
    p.add_argument('--step-sharp', type=Path, default=None, help='anchored sharp-corner candidate STEP')
    p.add_argument('--pad-r', type=float, default=None, help='pad outer radius mm (default 1.24 for STEP, 1.70 for legacy)')
    p.add_argument('--pad-top', type=float, default=None, help='pad top X mm (default 1.75 for STEP, 2.05 for legacy)')
    p.add_argument('--pad-corner-r', type=float, default=CANDIDATE_CORNER_R, help='nominal corner radius mm metadata')
    p.add_argument('--variants', nargs='+', default=['baseline', 'padded_sharp', 'padded_r03_step', 'padded_r05_step'])
    p.add_argument('--h', nargs='+', type=float, default=[0.32, 0.22, 0.18])
    p.add_argument('--out', type=Path, required=True)
    a = p.parse_args(argv)

    step_args = {'plain': a.step_plain, 'rounded': a.step_rounded, 'sharp': a.step_sharp}
    any_step = any(v is not None for v in step_args.values())
    if any_step and not all(v is not None for v in step_args.values()):
        raise SystemExit('STEP triple mode requires all three flags: --step-plain, --step-rounded, --step-sharp.')

    ok, missing = has_pc_fea_tools()
    if not ok:
        raise SystemExit(f'PC-only 3D FEA requires {missing}.')

    base_ref, target, mat_key, cad_mat, fillets = crosscheck.published(JOINT)
    shared_meta = dict(target=target, mat_key=mat_key, cad_material=cad_mat, published_fillets=fillets)

    if any_step:
        geometry_source = 'external_step_triple'
        pad_r = CANDIDATE_PAD_R if a.pad_r is None else float(a.pad_r)
        pad_top = CANDIDATE_TOP if a.pad_top is None else float(a.pad_top)
        solids_to_run = []
        input_steps = {}
        for label in ('plain', 'rounded', 'sharp'):
            sol, info = load_step_variant(step_args[label], label, base_ref)
            input_steps[label] = info
            solids_to_run.append((label, sol, shared_meta, info))
        plain_vol = input_steps['plain']['cad_volume_mm3']
        for label in ('plain', 'rounded', 'sharp'):
            input_steps[label]['delta_volume_vs_plain_mm3'] = round(
                input_steps[label]['cad_volume_mm3'] - plain_vol, 4
            )
    else:
        geometry_source = 'procedural_legacy_83657505'
        pad_r = LEGACY_PAD_R if a.pad_r is None else float(a.pad_r)
        pad_top = LEGACY_TOP if a.pad_top is None else float(a.pad_top)
        input_steps = {}
        solids_to_run = []
        for v in a.variants:
            sol, meta = build_variant_solid(v)
            solids_to_run.append((v, sol, meta, None))

    a.out.mkdir(parents=True, exist_ok=True)
    out_file = a.out / 'pc_fea_results.json'
    envelopes = j1506_envelopes()
    prof_prov = profile_provenance()
    runs = []
    failed_runs = []
    for h in a.h:
        for label, sol, meta, sinfo in solids_to_run:
            try:
                res_run = solve_solid(label, sol, meta, h, pad_top_x=pad_top, pad_r=pad_r, step_info=sinfo)
                res_run['status'] = 'OK'
                runs.append(res_run)
            except Exception as exc:
                fail_rec = dict(
                    variant=label,
                    h_mm=h,
                    status='FAILED',
                    step_sha256=(sinfo['step_sha256'] if sinfo else None),
                    step_filename=(sinfo['filename'] if sinfo else None),
                    error_type=type(exc).__name__,
                    error=str(exc),
                    peak_rss_gib=peak_rss_gib(),
                )
                failed_runs.append(fail_rec)
                print(f"{label:16s} h={h:.2f} FAILED: {type(exc).__name__}: {exc}", flush=True)
            ear_areas = [r['ear_patch_area_mm2'] for r in runs if 'ear_patch_area_mm2' in r]
            ear_spread_pct = (
                100.0 * (max(ear_areas) - min(ear_areas)) / max(1e-9, min(ear_areas))
                if ear_areas else 0.0
            )
            out_file.write_text(json.dumps(dict(
                schema='hand20.small_taps.little_pip_pad_pc_fea.v0.5',
                research_only=True,
                geometry_source=geometry_source,
                legacy_stress186_not_applicable_to_r124_x175=True,
                profile=prof_prov,
                joint=JOINT,
                next_joint=NEXT,
                pad_params=dict(
                    PAD_R=pad_r,
                    TOP=pad_top,
                    CORNER_R=float(a.pad_corner_r),
                    SEAT_X=SEAT,
                    ENTRY_X=ENTRY,
                    END=round(END, 4),
                    Y_TAP=round(Y_TAP, 4),
                    Z_TAP=round(Z_TAP, 4),
                ),
                input_steps=input_steps,
                j1506_envelopes=envelopes,
                ear_patch_area_spread_pct=round(ear_spread_pct, 4),
                completed_runs=len(runs),
                failed_runs_count=len(failed_runs),
                failed_runs=failed_runs,
                runs=runs,
            ), indent=2) + '\n')
    print(f'Wrote {len(runs)} OK + {len(failed_runs)} FAILED PC FEA runs ({geometry_source}) to {out_file}')


if __name__ == '__main__':
    main()
