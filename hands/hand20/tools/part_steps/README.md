# One STEP file per fabricated part

Cuts editable part files out of a finished, strict, neutral HAND20 export. It
never builds a release itself. Run it from `hands/hand20`, after the export and on
the same source.

```sh
# Slim, once all of its modules exist
python -m slim.build --variant all --pose neutral --final --out dist/slim
python -m tools.part_steps --profile slim --variant all

# Baseline
python build.py --variant all --pose neutral --final --out dist/baseline
python -m tools.part_steps --profile baseline --variant all

# Some modules only, written to dist/parts/slim/mechanism-partial
python -m slim.build --module thumb --module drives --out output/slim-thumb
python -m tools.part_steps --profile slim --partial --export output/slim-thumb

python -m pytest -q tools/part_steps
```

| Option | Meaning |
| --- | --- |
| `--variant` | `mechanism` (default), one cover, or `all`. A cover also rewrites the mechanism it shares. |
| `--export` | Folder holding one export per variant. Default `dist/<profile>`. |
| `--out` | Default `dist/parts`. |
| `--label` | `prototype` (default) or `fabrication`. Records the intended use in each file and the manifest. It is not an approval. |
| `--partial` | Accepts a strict export of some modules. Mechanism only, always labelled prototype. |

## Output

```
dist/parts/<slim|baseline>/mechanism/<assembly name>.step + manifest.json
dist/parts/<slim|baseline>/<cover>/<assembly name>.step   + manifest.json
```

File names are the part names used in the assembly STEP, GLB and BOM. Each file is
one coloured product in millimetres. Its origin is the neutral frame of the part's
link, the same as the STL. `world_from_step` places it in the neutral hand and
`step_from_world` goes back.

* **Included:** `print`, `machine`, `cast` and `textile` parts.
* **Left out:** every `buy` and `reference` item, so motors, screws, the board, wires
  and keepouts. The manifest lists them under `excluded` with the reason.
* **Covers** hold only their own parts. `shared_parts` points to the mechanism files.
* **Repeated parts** still get one file per name. `same_shape_as` names the first
  identical one, for ordering quantities. Copies turned differently in their link
  frame are not recognised, so the count of different shapes is an upper limit.

Each manifest row adds process, material, volume, limits in both frames, solid
count, SHA-256, measured deltas and `flags`: `nominal_size_no_tolerances` (every
part), `thread_not_modelled`, `confirm_on_sample`, `no_shrink_allowance`,
`no_mould_or_draft`, `no_flat_pattern`, `several_solids`, `no_drawing`. Read them
with the part's `meta` before making anything. A flag appears only if the builder
recorded the fact, so a missing thread flag does not prove there is no thread.

## What stops a run

* A diagnostic, posed, failed, wrong or incomplete export.
* `assembly.step`, STL files and manifest that disagree with each other.
* A stale export. Every fabricated part is rebuilt from the current source and
  compared, along with its link, process, material, colour and metadata.
* A written file that reopens invalid, in other units, or away from its place in the
  assembly. Limits: 0.001 mm on the centroid, 0.005 mm on each face position and
  size, and on volume the larger of 0.001 mm³ or ten parts in a million.
* Source edited during the run, or output files edited or added by hand. Move
  edited parts elsewhere before a rerun.

Nothing is replaced until every requested variant passes. The manifest records a
digest of the source files, the Git revision when there is one, and the digests of
the export it came from. Rebuilding only the mechanism leaves older cover folders
in place, so compare `source.sha256` or use `--variant all`.

## Limits

These are nominal shapes without tolerances, threads, finishes, shrink allowance,
mould design or flat patterns, unless a builder modelled them. The tool checks that
files match the assembly. It does not check that a part can be made, is strong
enough, or fits a real motor.
