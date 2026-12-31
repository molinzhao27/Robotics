"""Regenerate interface tables and unrouted KiCad placement. No serial or power I/O."""
import argparse
import csv
import io
import itertools
from pathlib import Path
from uuid import NAMESPACE_URL, uuid5

ROOT = Path(__file__).resolve().parent
# Physical order, first logical ID, Teensy receive, transmit, direction GPIO.
PORTS = (
    ("thumb", 17, 0, 1, 2),
    ("index", 1, 7, 8, 3),
    ("middle", 5, 15, 14, 4),
    ("ring", 9, 16, 17, 5),
    ("little", 13, 21, 20, 6),
)
NETS = ("SUPPLY", "RETURN", "LINE1", "LINE2")
# Each one-way segment includes a service allowance, excluding tap tails.
LENGTHS_MM = (500, 120, 80, 80, 60)
HOLES = tuple(itertools.product((-20, 20), (19, 29)))


def rows(header, data):
    buf = io.StringIO()
    writer = csv.writer(buf, lineterminator="\n")
    writer.writerow(header.split())
    writer.writerows(data)
    return buf.getvalue()


def tables():
    ports, nodes, board, harness = [], [], [], []
    for n, (digit, first, rx, tx, de) in enumerate(PORTS, 1):
        bus, proximal, distal = f"B{n}", f"J{n}", f"J{n+5}"
        ports.append((bus, digit, f"Serial{n}", rx, tx, de, proximal, distal, 8*n-24))
        names = ("opposition", "cmc", "mcp", "ip") if digit == "thumb" else (
            "spread", "mcp", "pip", "dip")
        joints = [digit + "_" + suffix for suffix in names]
        for j, joint in enumerate(joints):
            nodes.append((first+j, joint, bus, j+1, f"T{first+j:02}", "TBD", "TBD", "TBD"))
        taps = [f"T{first+j:02}" for j in range(4)]
        for pin, role in enumerate(NETS, 1):
            net = f"{bus}_{role}"
            board.append((net, proximal, pin, distal, pin, role))
            origins = [f"BOX{n}", f"{distal}.{pin}", *taps[:-1]]
            ends = [f"{proximal}.{pin}", *taps]
            for s, (a, b, mm) in enumerate(zip(origins, ends, LENGTHS_MM, strict=True)):
                harness.append((f"{bus}-S{s}", net, a, b, mm, 26 if pin < 3 else 28,
                                "power" if pin < 3 else "twist", "TBD"))
    return {
        "ports.csv": rows("bus digit uart rx tx de input output world_x_mm", ports),
        "axes.csv": rows("logical_id joint bus order tap vendor_address serial motor_pin_map", nodes),
        "nets.csv": rows("net in_ref in_pin out_ref out_pin role", board),
        "harness.csv": rows("span net origin end allowance_mm awg_target pair end_termination", harness),
    }


def uid(key):
    return str(uuid5(NAMESPACE_URL, "hand20/interposer/v1/" + key))


def footprint(ref, value, x, y, rotation, shapes):
    # Dorsal view. Convert world coordinates to KiCad +Y down.
    return f'''  (footprint "HAND20:{value}" (layer "F.Cu") (tedit 0)
    (tstamp {uid(ref)}) (at {100+x} {100-y} {rotation})
    (fp_text reference "{ref}" (at 0 -3.75) (layer "F.SilkS")
      (effects (font (size 0.8 0.8) (thickness 0.14))))
    (fp_text value "{value}" (at 0 0) (layer "F.Fab") hide
      (effects (font (size 0.65 0.65) (thickness 0.1))))
    {shapes.strip()}
  )'''


def connector(n):
    # Nominal land study, legacy DF57 catalogue p4. The pad envelope is centred,
    # 0.85 signal + 3.75 to far end. Drawing-only exclusion rectangle on Dwgs.User.
    bus = (n-1) % 5 + 1
    angle = 0 if n <= 5 else 180
    items = [
        '(fp_rect (start -3.7 -3) (end 3.7 3) (layer "F.CrtYd") (width 0.05) (fill none))',
        '(fp_rect (start -2.45 -1.45) (end 2.45 0.05) (layer "Dwgs.User") (width 0.05) (fill none))',
        '(fp_circle (center -2.65 -1.95) (end -2.47 -1.95) (layer "F.SilkS") (width 0.1) (fill solid))',
    ]
    for i, role in enumerate(NETS):
        num = 4*(bus-1)+i+1
        items.append(f'(pad "{i+1}" smd rect (at {1.2*i-1.8:.1f} -1.875 {angle}) (size 0.6 0.85) '
                     f'(layers "F.Cu" "F.Mask") (net {num} "B{bus}_{role}"))')
    for x in (-2.95, 2.95):
        items.append(f'(pad "" smd rect (at {x} 1.9 {angle}) (size 0.7 0.8) (layers "F.Cu" "F.Mask"))')
    return footprint(f"J{n}", "DF57_STUDY_NO_PASTE", bus*8-24, 12.5 if n <= 5 else 35.5,
                     angle, "\n    ".join(items))


def pcb():
    sections = ['''(kicad_pcb (version 20211014) (generator hand20)
  (general (thickness 1.2)) (paper "A4")
  (layers
    (0 "F.Cu" signal) (31 "B.Cu" signal)
    (34 "B.Paste" user) (35 "F.Paste" user)
    (36 "B.SilkS" user "B.Silkscreen") (37 "F.SilkS" user "F.Silkscreen")
    (38 "B.Mask" user) (39 "F.Mask" user)
    (40 "Dwgs.User" user "User.Drawings") (44 "Edge.Cuts" user)
    (46 "B.CrtYd" user "B.Courtyard") (47 "F.CrtYd" user "F.Courtyard")
    (48 "B.Fab" user) (49 "F.Fab" user))
  (setup (pad_to_mask_clearance 0))
  (net 0 "")''']
    for bus in range(1, 6):
        for j, role in enumerate(NETS, 1):
            sections.append(f'  (net {(bus-1)*4+j} "B{bus}_{role}")')
    sections.extend(connector(n) for n in range(1, 11))
    for i, (x, y) in enumerate(HOLES, 1):
        sections.append(footprint(f"H{i}", "M2_clearance", x, y, 0, '''
    (fp_circle (center 0 0) (end 2.5 0) (layer "F.CrtYd") (width 0.05) (fill none))
    (pad "" np_thru_hole circle (at 0 0) (size 2.4 2.4) (drill 2.4) (layers "*.Cu" "*.Mask"))'''))
    sections.append('''  (gr_rect (start 77 61) (end 123 91) (layer "Edge.Cuts") (width 0.05) (fill none))
  (gr_text "HAND20  /  UNROUTED  /  DO NOT FAB" (at 100 76) (layer "F.SilkS")
    (effects (font (size 1 1) (thickness 0.18))))
)''')
    return "\n".join(sections) + "\n"


def output(files, write):
    for name, data in files.items():
        path = ROOT / name
        if write:
            path.write_text(data, encoding="utf8")
        elif not path.exists() or data != path.read_text(encoding="utf8"):
            raise SystemExit(f"Missing or stale {name}. Run generator with --write.")
    print(("Wrote" if write else "Checked"), ", ".join(files))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--write", action="store_true")
    output({**tables(), "interposer.kicad_pcb": pcb()}, parser.parse_args().write)
