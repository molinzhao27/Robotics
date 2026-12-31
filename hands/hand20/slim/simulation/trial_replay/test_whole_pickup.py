"""Unit & negative-control tests for whole-pickup full-step auditing."""
import numpy as np

from slim.simulation.grasp import END, HOLD, RAISE
from slim.simulation.trial_replay.whole_pickup import StepContactAccumulator, evaluate_whole_pickup


def _synth_history(*, prelift_rot_deg: float = 2.0, prelift_disp_mm: float = 1.0, early_sup_loss_s: float | None = None):
    dt = 0.01
    n = int(round(END / dt))
    t = np.arange(n) * dt
    center = np.zeros((n, 3))
    rot = np.tile([1.0, 0.0, 0.0, 0.0], (n, 1))
    sup = np.where(t < RAISE, 0.3, 0.0)
    if early_sup_loss_s is not None:
        sup[(t >= early_sup_loss_s) & (t < RAISE)] = 0.0
    # Inject pre-lift displacement & rotation at t = 1.20 s
    idx = int(round(1.20 / dt))
    center[idx, 0] = prelift_disp_mm * 1e-3
    rad = np.deg2rad(prelift_rot_deg)
    rot[idx] = [np.cos(rad / 2.0), np.sin(rad / 2.0), 0.0, 0.0]
    return dict(t=t, center=center, rotation=rot, supported=sup), dt


def test_early_stator_hood_and_flip_prevent_false_clean_pass():
    """Even if t>=RAISE is 100% soft, pre-lift stator/hood/67deg flip MUST be rejected as rejected_early_snag."""
    v, dt = _synth_history(prelift_rot_deg=67.0, prelift_disp_mm=4.0, early_sup_loss_s=1.19)
    acc = StepContactAccumulator(dt)
    # Pre-lift transient stator hit @1.09s and hood touch @1.32s
    acc.record_step(1.09, {"drive_index_dip_stator": ("index_pip", "SUS304", "backing_or_hardware", 0.79, 0.02)}, [], [])
    acc.record_step(1.32, {"plate_thumb_ip_shell": ("thumb_ip", "TPU 95A", "clearance_hood", 0.15, 0.01)}, [], [])
    # Clean 100% soft hold after RAISE
    for ts in np.arange(RAISE, END, dt):
        acc.record_step(float(ts), {"plate_index_dip_cup": ("index_dip", "TPU 95A", "soft_elastomer_pad", 2.0, 0.05)}, [], [])

    hist_sc = {"retained": True, "failed": ""}
    hist_tips = {"verdict": "clean_full_soft"}
    wp = evaluate_whole_pickup(v, acc, hist_sc, {"clean_functional_grasp": True}, hist_tips, {"new_part_contacts": []})

    assert wp["whole_pickup_class"] == "rejected_early_snag"
    assert wp["clean_whole_pickup_full_soft"] is False
    assert wp["false_clean_prevented"] is True
    assert any("backing_or_hardware" in r for r in wp["no_go_reasons"])
    assert any("clearance_hood" in r for r in wp["no_go_reasons"])
    assert any("prelift_excessive_rotation" in r for r in wp["no_go_reasons"])
    assert wp["prelift_kinematics"]["support_lost_first_s"] == 1.19


def test_clean_whole_pickup_full_soft_passes_only_when_entire_sequence_is_clean():
    v, dt = _synth_history(prelift_rot_deg=3.0, prelift_disp_mm=1.5)
    acc = StepContactAccumulator(dt)
    for ts in np.arange(1.0, END, dt):
        acc.record_step(float(ts), {
            "plate_index_dip_cup": ("index_dip", "Cast elastomer, nominal Shore A 40 soft warm white", "soft_elastomer_pad", 1.5, 0.04),
            "thumb_ip_pad": ("thumb_ip", "Polyurethane elastomer, nominal Shore A 40", "soft_elastomer_pad", 1.5, 0.04),
        }, [], [])

    wp = evaluate_whole_pickup(v, acc, {"retained": True, "failed": ""}, {"clean_functional_grasp": True}, {"verdict": "clean_full_soft"}, {"new_part_contacts": []})
    assert wp["whole_pickup_class"] == "clean_whole_pickup_full_soft"
    assert wp["clean_whole_pickup_full_soft"] is True
    assert wp["false_clean_prevented"] is False
    assert wp["no_go_reasons"] == []


def test_unknown_material_at_any_step_fails_closed():
    v, dt = _synth_history()
    acc = StepContactAccumulator(dt)
    acc.record_step(1.10, {"mystery_part": ("index_dip", "", "unknown_material", 0.25, 0.01)}, [], [])
    acc.record_step(2.60, {"thumb_ip_pad": ("thumb_ip", "Polyurethane elastomer, nominal Shore A 40", "soft_elastomer_pad", 2.0, 0.03)}, [], [])
    wp = evaluate_whole_pickup(v, acc, {"retained": True, "failed": ""}, {"clean_functional_grasp": True}, {"verdict": "clean_full_soft"}, {"new_part_contacts": []})
    assert wp["whole_pickup_class"] == "rejected_unknown_material"
    assert wp["clean_whole_pickup_full_soft"] is False
    assert any("unknown_material" in r for r in wp["no_go_reasons"])
