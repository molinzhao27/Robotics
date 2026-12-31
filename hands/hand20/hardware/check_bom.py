#!/usr/bin/env python3
"""Count fasteners in an exported HAND20 bom.csv and compare with crosswalk.csv.

    python3 check_bom.py baseline path/to/bom.csv
    python3 check_bom.py slim path/to/bom.csv
    python3 check_bom.py slim --subset path/to/module_bom.csv
    python3 check_bom.py mockup path/to/slim-mockup-output/bom.csv

Exit 0: every fastener row is mapped, counts agree (or subset rules pass), and
no SKU contradicts the crosswalk. UNKNOWN and MEASURE lines can still be
present: read them before ordering or assembling.
Exit 1: a CHECK line needs a look. Exit 2: the input cannot be read.
Slim reference counts cover the hard hand only (no wiring or covers).
A Slim BOM that lists plate_shield is a Plate hand: its four guard screws must
be the longer S8p. Any other Slim BOM must keep S8. The two are not alternatives.
It checks names, SKUs and counts only. It says nothing about physical fit.
"""
import csv
import re
import sys
from collections import Counter
from pathlib import Path

HARDWARE = re.compile(r"(_screw(_\d+)?|_insert|_nut|_washer)$")
PLATE_SHIELD = "plate_shield"
INSULATOR = re.compile(r"^((palm_)?board_\d+_insulator|palm_board_insulator_\d+)$")
PLACEHOLDERS = {"TBD"}                  # CAD text that means "no part chosen"

# Known-unsuitable SKUs that must fail loudly if ever entered into a BOM.
FORBIDDEN_PATTERNS = (
    (re.compile(r"^SNZCXS-M1\.6-.*-ALK$", re.I),
     "nylon-patch -ALK halves max tightening torque to 0.05 N*m (unsuitable on rotor/drive joints)"),
    (re.compile(r"^EH02(06|14|16)$", re.I),
     "Azuma EH0206/14/16 has dk=4.0 mm (>3.8 mm baseline counterbore limit); no equivalence without CAD redesign"),
    (re.compile(r"^(ISO\s*4762|DIN\s*912).*M1\.6", re.I),
     "ISO 4762 / DIN 912 M1.6 head (3.0x1.6) fails the 2.65x0.55 recess"),
)

MOCKUP_STAND_QTY = {"M1": 17, "M2": 5, "M2s": 4, "M3": 26, "M4": 15}
MOCKUP_PETG_HAND_PARTS = 23


def _load_rules(design, table_path=None):
    table = Path(table_path) if table_path else Path(__file__).with_name("crosswalk.csv")
    with table.open(newline="", encoding="utf-8") as stream:
        return [r for r in csv.DictReader(stream) if r["design"] == design]


def _allowed_skus(rule):
    allowed = []
    primary = (rule.get("candidate") or "").strip()
    if primary:
        allowed.append(primary)
    for alt in (rule.get("alternatives") or "").split(";"):
        alt = alt.strip()
        if alt and alt not in allowed:
            allowed.append(alt)
    return allowed


def _check_forbidden(name, sku, design, rule):
    for pattern, reason in FORBIDDEN_PATTERNS:
        if pattern.search(sku):
            return f"unsuitable SKU on {name}: {sku} ({reason})"
    if design == "slim" and rule["id"] == "S1r" and sku in ("SNZCXS-M1.6-4", "SNZCXS-M1.6-5"):
        return (f"dangerous rotor screw on {name}: {sku} exceeds J1506 2.20 mm MAX open-through depth "
                "(Slim requires 3 mm SNZCXS-M1.6-3)")
    return None


def check_mockup(bom_path, table_path=None):
    """Validate the Slim passive fit mockup BOM (item, qty hand, qty with stand, used at, accept)."""
    rules = _load_rules("mockup", table_path)
    with open(bom_path, newline="", encoding="utf-8-sig") as stream:
        reader = csv.DictReader(stream)
        required = {"item", "qty hand", "qty with stand", "used at", "accept"}
        missing = required - set(reader.fieldnames or ())
        if missing:
            raise ValueError(f"Mockup BOM lacks columns: {', '.join(sorted(missing))}")
        rows = list(reader)

    counts_hand, counts_stand = Counter(), Counter()
    problems, notes, seen = [], [], set()
    has_hex_key = False
    for row in rows:
        item = (row["item"] or "").strip()
        if not item:
            continue
        if item in seen:
            problems.append(f"duplicate item: {item}")
            continue
        seen.add(item)
        if re.search(r"2\.5\s*mm\s+hex\s+key", item, re.I):
            has_hex_key = True
            continue
        if re.search(r"^PETG\b", item, re.I):
            notes.append(f"filament estimate: {item} ({row['qty hand']} hand / {row['qty with stand']} with stand)")
            continue
        hits = [r for r in rules if r["name_regex"] and re.search(r["name_regex"], item, re.I)]
        if len(hits) != 1:
            problems.append(f"unmapped mockup hardware item: {item}")
            continue
        rule = hits[0]
        try:
            q_hand = int(row["qty hand"])
            q_stand = int(row["qty with stand"])
        except ValueError as err:
            raise ValueError(f"non-integer quantity for {item}: {err}") from err
        if q_hand < 0 or q_stand < q_hand or (q_hand == 0 and q_stand == 0):
            problems.append(f"invalid quantities for {item}: hand={q_hand}, with_stand={q_stand}")
            continue
        counts_hand[rule["id"]] += q_hand
        counts_stand[rule["id"]] += q_stand

    hand_screws = counts_hand["M1"] + counts_hand["M2"] + counts_hand["M2s"]
    stand_screws = counts_stand["M1"] + counts_stand["M2"] + counts_stand["M2s"]
    hand_hw = hand_screws + counts_hand["M3"] + counts_hand["M4"]
    stand_hw = stand_screws + counts_stand["M3"] + counts_stand["M4"]
    default_step_solids = MOCKUP_PETG_HAND_PARTS + hand_hw
    lines = [
        f"mockup: {hand_screws} screws ({stand_screws} with stand), "
        f"{counts_hand['M3']} locknuts ({counts_stand['M3']} with stand), "
        f"{counts_hand['M4']} washers; {hand_hw} hardware ({stand_hw} with stand; "
        f"{default_step_solids} default hardware-inclusive STEP with {MOCKUP_PETG_HAND_PARTS} PETG hand parts); "
        f"0 motors (unpowered Slim passive fit hand)"
    ]
    for rule in rules:
        rid = rule["id"]
        nh, ns = counts_hand[rid], counts_stand[rid]
        ref_h, ref_s = int(rule["qty_ref"]), MOCKUP_STAND_QTY[rid]
        lines.append(
            f"  {rid:5} {nh:4} ({ns:2} w/stand)  {rule['use']}: "
            f"{rule['thread']} x {rule['length_mm'] or '-'}  {rule['candidate']} [{rule['status']}]"
        )
        if nh != ref_h:
            problems.append(f"{rid} hand count {nh}, reference {ref_h}")
        if ns != ref_s:
            problems.append(f"{rid} with-stand count {ns}, reference {ref_s}")
    if not has_hex_key:
        problems.append("missing 2.5 mm hex key tool row")
    if not counts_hand:
        problems.append("no mockup fasteners found")
    lines += [f"  NOTE: {n}" for n in notes]
    return lines, problems


def check(design, bom_path, *, subset=False, table_path=None):
    if design == "mockup":
        return check_mockup(bom_path, table_path=table_path)

    rules = _load_rules(design, table_path)
    with open(bom_path, newline="", encoding="utf-8-sig") as stream:
        reader = csv.DictReader(stream)
        missing = {"name", "quantity", "sku", "process"} - set(reader.fieldnames or ())
        if missing:
            raise ValueError(f"BOM lacks columns: {', '.join(sorted(missing))}")
        rows = list(reader)

    plate = design == "slim" and any((row["name"] or "").strip() == PLATE_SHIELD for row in rows)
    if plate:
        swaps = {r["name_regex"]: r for r in _load_rules("slim-plate", table_path)}
        rules = [swaps.get(r["name_regex"], r) for r in rules]

    counts, problems, seen, motors = Counter(), [], set(), 0
    kinds, blank, other, proc_counts = Counter(), Counter(), [], Counter()
    alt_used, insulators = Counter(), 0
    for row in rows:
        name = (row["name"] or "").strip()
        sku = (row["sku"] or "").strip()
        process = (row["process"] or "").strip()
        if sku.upper() in PLACEHOLDERS:
            sku = ""
        if process == "reference":
            proc_counts["reference"] += int(row["quantity"])
            continue
        if name in seen:
            problems.append(f"duplicate name (two variants merged?): {name}")
            continue
        seen.add(name)
        quantity = int(row["quantity"])
        if quantity <= 0:
            problems.append(f"non-positive quantity for {name}: {quantity}")
            continue
        proc_counts[process] += quantity
        if sku == "Mosrac J1506":
            motors += quantity
        if INSULATOR.search(name):
            insulators += quantity
            continue
        match = HARDWARE.search(name)
        if not match:
            if process == "buy" and not sku:
                other.append(name)
            continue
        kinds[match.group(1).split("_")[1]] += quantity
        hits = [r for r in rules if r["name_regex"] and re.search(r["name_regex"], name)]
        if len(hits) != 1:
            problems.append(f"unmapped hardware: {name} (sku {sku or 'none'})")
            continue
        rule = hits[0]
        counts[rule["id"]] += quantity
        if not sku:
            blank[rule["id"]] += quantity
            continue
        forbidden = _check_forbidden(name, sku, design, rule)
        if forbidden:
            problems.append(forbidden)
            continue
        if not rule["status"].startswith("match"):
            problems.append(f"SKU not reviewed: {name} has {sku}, crosswalk is {rule['status']}")
            continue
        allowed = _allowed_skus(rule)
        if sku not in allowed:
            problems.append(
                f"SKU differs: {name} has {sku}, crosswalk allows {', '.join(allowed) or 'none'}"
            )
        elif sku != (rule["candidate"] or "").strip():
            alt_used[(rule["id"], sku)] += quantity

    mode_tag = " [subset]" if subset else ""
    lines = [
        f"{design}{mode_tag}: {kinds['screw']} screws, {kinds['insert']} inserts, "
        f"{kinds['nut']} nuts, {kinds['washer']} washers; "
        f"motors {motors} (purchased once per axis)",
        f"  parts by process: print={proc_counts['print']}, machine={proc_counts['machine']} "
        f"(incl. {insulators} board insulators), cast={proc_counts['cast']}, "
        f"buy={proc_counts['buy']}, reference={proc_counts['reference']}",
    ]
    unknown, measure = [], []
    for rule in rules:
        rid = rule["id"]
        n, ref = counts[rid], int(rule["qty_ref"])
        alts = (rule.get("alternatives") or "").strip()
        alt_suffix = f" (alt: {alts})" if alts else ""
        lines.append(
            f"  {rid:5} {n:4}  {rule['use']}: {rule['thread']} x {rule['length_mm']}"
            f"  {rule['candidate'] or 'NO SKU'}{alt_suffix} [{rule['status']}]"
        )
        if subset:
            if n > ref:
                problems.append(f"{rid} subset count {n} exceeds full reference {ref}")
        elif n != ref:
            source = "reference" if design == "baseline" else "hard-hand reference"
            problems.append(f"{rid} count {n}, {source} {ref}")
        if blank[rid]:
            what = f"{blank[rid]} x {rid} ({rule['use']})"
            if rule["candidate"]:
                alt_note = f" (verified PDF alt: {alts})" if alts else ""
                unknown.append(
                    f"{what}: BOM SKU blank or TBD; {rule['candidate']}{alt_note} is only a nominal candidate"
                )
            else:
                unknown.append(f"{what}: no SKU in BOM and no candidate")
        screen = (rule.get("screen_mm") or "").strip()
        qual = (rule.get("qualification") or "").strip()
        if n > 0 and qual == "measured-only" and screen:
            alt_note = f"; alt {alts}" if alts else ""
            measure.append(
                f"{n} x {rid} ({rule['use']}): {qual}, screen {screen} mm under head"
                f" ({rule['candidate']}{alt_note})"
            )
    for (rid, sku), qty in sorted(alt_used.items()):
        measure.append(f"{qty} x {rid}: using listed alternative SKU {sku} (confirm lot & drive fit)")
    if other:
        unknown.append(f"other bought parts without SKU, outside this crosswalk: {', '.join(other)}")
    if not counts:
        problems.append("no fasteners found")
    if design == "slim":
        if plate:
            lines.append("  Plate cover fitted: guard screws checked as S8p (M2x8), which also hold the shield.")
        if "wrist_interposer" in other:
            lines.append("  Slim mechanism (with wiring/interposer, no covers): excludes spares/covers — NOT a final order list.")
        else:
            lines.append("  Slim hard-hand only (no wiring or covers): these counts are NOT an order list.")
    lines += [f"  MEASURE: {m}" for m in measure]
    lines += [f"  UNKNOWN: {u}" for u in unknown]
    return lines, problems


def main(argv):
    subset = False
    args = []
    for arg in argv:
        if arg == "--subset":
            subset = True
        else:
            args.append(arg)
    if len(args) != 2 or args[0] not in ("baseline", "slim", "mockup"):
        print(__doc__.strip(), file=sys.stderr)
        return 2
    design, bom_path = args
    if subset and design == "mockup":
        print("--subset is not supported for mockup BOMs", file=sys.stderr)
        return 2
    try:
        lines, problems = check(design, bom_path, subset=subset)
    except (OSError, ValueError, KeyError) as error:
        print(f"cannot check: {error}", file=sys.stderr)
        return 2
    summary = f"  {len(problems)} item(s) to check" if problems else "  No name, count or SKU mismatch"
    print("\n".join(lines + [f"  CHECK: {p}" for p in problems] + [summary]))
    return 1 if problems else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
