"""Export the checked solids for all four distinct drive variants. Run on 1 CPU."""
import json
from pathlib import Path
import onecpu
onecpu.limit_one_thread()
import cadquery as cq
import miter as G

OUT = Path(__file__).parent / 'exports'
OUT.mkdir(exist_ok=True)
DISTINCT_JOINTS = ('index_mcp', 'index_pip', 'little_mcp', 'little_pip')


def color(h):
    return cq.Color(*[int(h[i:i + 2], 16) / 255 for i in (1, 3, 5)])


def save(parts, name):
    a = cq.Assembly(name=name)
    for p in parts:
        a.add(p.shape, name=p.name, color=color(p.color))
    a.export(str(OUT / f'{name}.step'), write_pcurves=False)


def main():
    log = {}
    for joint in DISTINCT_JOINTS:
        parts = G.drive(joint)
        P = {p.name: p for p in parts}
        save([P['pinion'], P['joint_gear']], f'{joint}_pair')
        save([p for p in parts if p.name not in ('pinion', 'joint_gear')], f'{joint}_stack')  # same frame as the pair
        log[joint] = {
            p.name: dict(
                valid=p.shape.isValid(),
                solids=len(p.shape.Solids()),
                volume_mm3=round(p.shape.Volume(), 2),
                bbox=[
                    round(v, 3)
                    for v in (
                        p.shape.BoundingBox().xmin, p.shape.BoundingBox().xmax,
                        p.shape.BoundingBox().ymin, p.shape.BoundingBox().ymax,
                        p.shape.BoundingBox().zmin, p.shape.BoundingBox().zmax,
                    )
                ],
            )
            for p in parts
        }
    save(
        [p for p in G.cassette() if p.name in ('cassette_cap', 'cassette_block', 'test_arm')],
        'bench_cassette_index_mcp',
    )
    (OUT / 'build.json').write_text(json.dumps(log, indent=1))
    bad = [(j, n) for j, d in log.items() for n, v in d.items() if not v['valid']]
    print('invalid', bad)
    assert not bad


if __name__ == '__main__':
    main()
