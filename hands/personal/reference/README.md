# Reproduce the hand checks

The [motion studio](../hardware/viewer/) works without this archive. Use [geometry.zip](geometry.zip) for the geometry checks on a **fresh checkout**. It contains the 67 hand meshes, five joint descriptions, the slim surface and eight fitted glove poses used by the retained reports. These are numeric model inputs. Photos, local environments, printer instructions and motor commands are excluded.

The glove analysis checks the exact vertex and triangle sequence. A fresh CAD export can triangulate the same palm differently. Keep the reference inputs separate from modified designs. Extracting this archive into an existing build will replace files in `out/`.

## Check the published design

Start at the Robotics repository root with [uv](https://docs.astral.sh/uv/) installed. Use Python 3.12 for CAD.

```sh
uv venv --python 3.12 .venv
uv pip install --python .venv/bin/python -r hands/personal/requirements.txt
source .venv/bin/activate
cd hands/personal
python -m zipfile -e reference/geometry.zip out
python -m hardware.grip.verify -j 4
```

For a short check, use `python -m hardware.grip.verify sim kit`. The full run includes a real slicing test that needs Anycubic Slicer Next for macOS. The [earlier ten-line design](../hardware/REBUILD.md) has its own geometry, CAD and plate checks.

After changing a part, follow the [CAD rebuild](../hardware/REBUILD.md#after-a-geometry-change) and review the new measurements before replacing a reference. The archive supplies meshes for checking the released design. Editable CAD and full build instructions live with each part.
