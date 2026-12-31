"""Conservative straight insertion and key access at the four index stations."""
import json

import cadquery as cq

from build import HERE, cyl
from chain import INDEX, parts
from handcad.core import place
from handcad.skeleton import drive_frame


def check(records):
    # Sweep the entire occupied section out by 30 mm along +X. Closing
    # the centre holes and ear pin holes only makes the test stricter.
    barrel = cyl(-9.55, .75, 16)
    front = (cq.Workplane("YZ", origin=(.75, 0, 0)).rect(16.6, 16.6)
             .extrude(39.).edges("|X").fillet(1.6).val())
    envelope = barrel.fuse(front)
    lane = cyl(-40., -8.95, 4.)
    result = {}
    carriers = ["seat", "index_spread_yoke", "index_pip_seat", "index_pip_yoke"]
    for j, name in zip(INDEX, carriers, strict=True):
        frame = drive_frame(j.name)
        trial = place(envelope, frame)
        carrier = records[name][1]
        volume = trial.intersect(carrier).Volume()
        assert volume < 1e-6, (name, volume)
        tool = place(lane, frame)
        for other, (_, shape) in records.items():
            overlap = tool.intersect(shape).Volume()
            assert overlap < 1e-6, (j.name, other, overlap)
        result[j.name] = dict(bare_carrier=name, insertion_envelope_interference_mm3=volume,
                              neutral_key_lane_diameter_mm=4, parts_checked=len(records))
    return result


if __name__ == "__main__":
    result = check(parts())
    (HERE / "index/access.json").write_text(json.dumps(result, indent=2) + "\n")
    print(result)
