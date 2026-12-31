"""Do the simplified links still enclose every rigid finger and thumb solid?

python envelope_check.py ../..   (folder containing handcad/). Prints mm3 outside.
Passes only when nothing beyond kernel noise is left out. No tolerance is applied.
"""
import sys

import numpy as np

import clash
import hand as h

NOISE = 0.01                                    # mm3, boolean residue only


def outside(shape, proxy):
    return shape.Volume() - shape.intersect(proxy).Volume()


def main(root):
    sys.path.insert(0, root)
    from handcad import fingers, mounts, thumb
    from handcad.core import place
    from handcad.skeleton import drive_frame
    result = {"seat": outside(mounts.seat(), clash.stator())}
    parts = fingers.build() + thumb.build()
    for d in h.DIGITS:
        names = [f"{d}_{s}" for s in h.SUFFIX[d]]
        for i, j in enumerate(names):
            frame = drive_frame(j)
            inv = np.linalg.inv(frame)
            if i == 3:
                proxy = clash.rotor("tip", h.lengths(d)[2])
            else:
                if i == 0:
                    link = clash.rotor("base", 24, 23 if d == "thumb" else 0.0)
                else:
                    link = clash.rotor("cmc" if j == "thumb_cmc" else "link", h.lengths(d)[i - 1])
                proxy = link.fuse(clash.put(clash.stator(), inv @ drive_frame(names[i + 1])))
            for p in parts:
                # The cast thumb grip is soft and is reported only by baseline_check.
                if p.link == j and p.name != "thumb_ip_grip":
                    result[p.name] = outside(place(p.shape, inv), proxy)
    return result


if __name__ == "__main__":
    out = main(sys.argv[1])
    bad = {k: round(v, 3) for k, v in out.items() if v > NOISE}
    print(len(out), "solids checked, outside:", bad or "none")
    sys.exit(bool(bad))
