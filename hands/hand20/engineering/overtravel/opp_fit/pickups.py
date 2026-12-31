"""Replay the clean pickups at 1000 Hz and log the thumb opposition angle in every case.

python -m engineering.overtravel.opp_fit.pickups SNAPSHOTS MANIFEST ball183 --out ball183.json     # ball180, ball183, card170

SNAPSHOTS holds the three studies, MANIFEST is the calibration Plate export they used. The
studies' own code, trials, offsets and controls run unchanged. Only `mj_step` is watched, so
without `--cap` nothing here can alter a result. `--cap 77.5` moves the upper opposition
limit of the compiled model, in memory only. Each case is compared with its stored verdict.
Historic calibration CAD, simulation only.
"""
from __future__ import annotations

import argparse
import csv
import json
import sys
from dataclasses import replace
from hashlib import sha256
from pathlib import Path
from time import monotonic

import mujoco
import numpy as np

import slim.simulation.search as search

JOINTS = 'thumb_opposition', 'thumb_cmc'
STUDY = {'ball180': ('ball180', 'ball_cmc60', 'ball180_cmc60_summary.json'),
         'ball183': ('ball183', 'ball_cmc60_v2', 'ball183_summary.json'),
         'card170': ('cardbalance170', 'card_balance', 'card_balance_summary.json')}
KEYS = 'sim_retained', 'whole_pickup_class', 'end_lift_mm', 'max_slip_mm', 'peak_torque_Nm'


class Watch:
    """Least and most joint angle (degrees) and joint torque over every physics step."""

    def __init__(self, cap=None):
        self.step, self.cap = mujoco.mj_step, cap
        self.reset()

    def reset(self):
        self.model, self.low, self.high, self.torque, self.steps = None, np.full(2, 1e9), np.full(2, -1e9), 0., 0

    def __call__(self, m, d, *a, **k):
        if self.model is not m:
            self.reset()
            self.model = m
            self.at = [m.joint(j).qposadr[0] for j in JOINTS]
            self.act = next(i for i in range(m.nu) if m.actuator_trnid[i, 0] == m.joint(JOINTS[0]).id)
            if self.cap is not None:
                m.jnt_range[m.joint(JOINTS[0]).id, 1] = m.actuator_ctrlrange[self.act, 1] = np.radians(self.cap)
            self.see(d)
        self.step(m, d, *a, **k)
        self.see(d)
        self.steps += 1

    def see(self, d):
        q = np.degrees(d.qpos[self.at])
        self.low, self.high = np.minimum(self.low, q), np.maximum(self.high, q)
        self.torque = max(self.torque, abs(float(d.actuator_force[self.act])))

    def row(self):
        return {'opposition_deg': [round(float(self.low[0]), 3), round(float(self.high[0]), 3)],
                'cmc_most_deg': round(float(self.high[1]), 3), 'opposition_peak_Nm': round(self.torque, 4), 'steps': self.steps}


def stored(folder: Path, winner):
    rows = {}
    for f in sorted((folder / 'out').glob('stage[23]*.csv')):
        for r in csv.DictReader(f.open()):
            if r['candidate'] == winner:
                rows[r['case']] = {k: r[k] for k in KEYS}
    return rows


def cases(study, folder, mod, w):
    """(label, split, call) for the winner: nominal, training, sealed held-out, controls."""
    if study == 'card170':
        base = mod._bs_from_dict(w['spec'])
        held = replace(base, oblique=replace(base.oblique, trial=replace(base.oblique.trial, grip=base.oblique.trial.pre)))
        offs = [('nominal', (0., 0., 0.)), *mod.TRAIN_WORLD_2MM], mod.NEW_HELD_OUT_CARD170
        call = lambda c, off=(0., 0., 0.), **k: mod._eval_one((mod._bs_to_dict(c), '', '', off, k))
    else:
        t = mod._trial_from_dict(w['trial'])
        sealed = mod.SEALED_HELD_OUT_BALL180 if study == 'ball180' else mod.SEALED_HELD_OUT_BALL183
        offs = [('nominal', None), *mod.TRAIN_AXIAL_2MM], sealed
        if study == 'ball180':
            base, held = t, replace(t, grip=t.pre)
            call = lambda c, off=None, **k: mod._eval_case(*mod.CTX, '', c, '', '', off_kw=off, **k)[0]
        else:
            base = mod.SphereCand(name=w['candidate_id'], trial=t, th_lead=w['th_lead'])
            held = replace(base, trial=replace(t, grip=t.pre))
            call = lambda c, off=None, **k: mod.simulate_cand(*mod.CTX[:3], c, cad=mod.CTX[4], solids=mod.CTX[5], off_kw=off, **k)[0]
    for split, group in zip(('training', 'held_out'), offs):
        for label, off in group:
            yield label, split, (lambda off=off: call(base, off) if off is not None else call(base))
    yield 'held_open', 'control', lambda: call(held)
    yield 'unpowered', 'control', lambda: call(base, unpowered=True)
    yield 'release', 'control', lambda: call(base, release=True)
    yield 'slick_mu0.08', 'control', lambda: call(base, mu=mod.CONTACT['slick_friction'])
    yield 'half_step', 'control', lambda: call(base, dt=.0005)


def main():
    import importlib
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('snapshots', type=Path)
    p.add_argument('manifest', type=Path)
    p.add_argument('study', choices=tuple(STUDY))
    p.add_argument('--cap', type=float, help='upper opposition limit in the model, degrees')
    p.add_argument('--out', type=Path, required=True)
    a = p.parse_args()
    folder, package, summary = STUDY[a.study]
    folder = a.snapshots / folder
    # Run the snapshot's own package. Everything it imports comes from this checkout.
    search.__path__.insert(0, str(folder / 'hand20/slim/simulation/search'))
    mod = importlib.import_module(f'slim.simulation.search.{package}.search')
    from slim.simulation import audit, inertia, replay, rig as rigs
    from slim.simulation.trial_replay.recorder import _validate_manifest_header
    rig = rigs.load('slim')
    data = inertia.read_manifest(rig, a.manifest, provisional=False)
    inert, solids = inertia.resolve(rig, data), audit.Solids(data)
    cad = replay.contacts(rig, replay.pieces(data, 'slab'))
    mod.CTX = rig, inert, data, _validate_manifest_header(a.manifest, data), cad, solids
    if a.study == 'card170':
        mod._W.update(rig=rig, data=data, inert=inert, solids=solids, cad=cad)
    w = json.loads((folder / 'out' / summary).read_text())['frozen_winner']
    old, watch, out = stored(folder, w['candidate_id']), Watch(a.cap), {}
    mujoco.mj_step = watch
    for label, split, run in cases(a.study, folder, mod, w):
        t = monotonic()
        r = run()
        was = old[label]
        same = str(r['sim_retained']) == was['sim_retained'] and r['whole_pickup_class'] == was['whole_pickup_class']
        out[label] = {'split': split, **watch.row(), 'class': r['whole_pickup_class'], 'retained': r['sim_retained'], 'same_verdict_as_stored': same,
                      'lift_change_mm': round(abs(r['end_lift_mm'] - float(was['end_lift_mm'])), 4)}
        print(a.study, label, json.dumps(out[label]), f'{monotonic() - t:.1f}s', file=sys.stderr, flush=True)
        a.out.write_text(json.dumps({'study': a.study, 'cap_deg': a.cap, 'winner': w['candidate_id'], 'fingerprint': w['fingerprint_sha256'],
                                     'manifest_sha256_16': sha256(a.manifest.read_bytes()).hexdigest()[:16], 'cases': out}, indent=1) + '\n')


if __name__ == '__main__':
    main()
