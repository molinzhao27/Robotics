"""Smoke test for the portable PC assembly import API (relative, no hardcoded paths)."""
from pathlib import Path
import sys

# Support running directly via `python test_api.py` from any working directory
PKG_PARENT = str(Path(__file__).resolve().parent.parent)
if PKG_PARENT not in sys.path:
    sys.path.insert(0, PKG_PARENT)

from gears import JOINTS, Part, cassette, drive, gear_spec, motor, pinion_angle, pinion_sweep


def main():
    spec = gear_spec()
    assert len(JOINTS) == 8
    assert spec["module_heel_mm"] == 0.5
    assert spec["teeth"] == [20, 20]
    assert spec["cheek_bush_bore_mm"] == 4.5
    assert spec["hub_flange_od_mm"] == 12.8

    # Verify signed pinion rotation convention (native vs YZ-mirrored)
    assert pinion_angle("little_mcp", 45.0, mirror=False) == -45.0
    assert pinion_angle("little_mcp", 45.0, mirror=True) == -45.0   # little has side=+1 (not mirrored)
    assert pinion_angle("index_mcp", 45.0, mirror=False) == -45.0
    assert pinion_angle("index_mcp", 45.0, mirror=True) == +45.0    # index has side=-1 (mirrored)

    p_nat = drive("index_mcp")
    p_mir = drive("index_mcp", mirror=True)
    p_lit = drive("little_pip")
    p_nodowel = drive("index_mcp", mirror=True, exclude=("dowel",))
    assert len(p_nat) == 11 and len(p_mir) == 11 and len(p_lit) == 11 and len(p_nodowel) == 10
    assert all(isinstance(p, Part) and p.shape.isValid() for p in p_nat + p_mir + p_lit)

    jg_nat = [p for p in p_nat if p.name == "joint_gear"][0].shape.BoundingBox()
    jg_mir = [p for p in p_mir if p.name == "joint_gear"][0].shape.BoundingBox()
    assert jg_nat.xmax > 6.0 and jg_mir.xmin < -6.0, (jg_nat, jg_mir)

    st, ro = motor(JOINTS["little_mcp"]["d"])
    assert st.isValid() and ro.isValid()
    sw = pinion_sweep(JOINTS["little_mcp"]["lim"])
    assert sw.isValid()

    print(
        "IMPORT_API_OK",
        f"joints={len(JOINTS)}",
        f"native_xmax={jg_nat.xmax:.2f}",
        f"mirror_xmin={jg_mir.xmin:.2f}",
    )


if __name__ == "__main__":
    main()
