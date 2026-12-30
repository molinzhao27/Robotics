"""Illustrated bench guide using vector outlines of the exported parts."""

from __future__ import annotations

import json
import re
from pathlib import Path

import numpy as np
from reportlab.lib.colors import HexColor
from reportlab.lib.pagesizes import letter
from reportlab.lib.utils import simpleSplit
from reportlab.pdfbase.pdfmetrics import stringWidth
from reportlab.pdfgen import canvas

from cad.verify import Check, solid
from deskarm.geometry import FORE, REACHING, ROOT, UPPER, frames
from deskarm.pivot import swing

W, H = letter
L, R = 38, W - 38
B = R - L
INK, MUTED, TEAL = "#172f3b", "#4d626d", "#00695f"
GREY, MINT, WHITE = "#d3dede", "#e7f4ef", "#ffffff"
EMBER, WARM = "#994117", "#fff0e6"
REG, BOLD, MONO = "Helvetica", "Helvetica-Bold", "Courier-Bold"
PATH = ROOT / "output/pdf/Build-guide.pdf"
LINKS = {
    "HX-35HM": "https://www.hiwonder.com/products/hx-35hm",
    "HX-35H": "https://www.hiwonder.com/products/hx-35h",
    "BusLinker V3": "https://wiki.hiwonder.com/projects/BusLinker/en/latest/docs/1_BusLinker_V3.0_Servo_Debugging_Board_User_Manual.html",
    "Kobra X": "https://store.anycubic.com/products/kobra-x",
    "PLA": "https://help.prusa3d.com/article/pla_2062",
}


class Guide:
    page_count = 9

    def __init__(self, path: Path):
        path.parent.mkdir(parents=True, exist_ok=True)
        self.c = canvas.Canvas(str(path), pagesize=letter, invariant=True, pageCompression=1)
        self.c.setTitle(("Deskarm Talon | Kobra X build and fit guide"))
        self.c.setAuthor("Deskarm")
        self.c.setCreator("Deskarm build tools")
        self.count = 0
        self.ck = Check()
        self.db = {}
        for n, g in zip(self.ck.names, self.ck.shapes):
            self.db.setdefault(n, []).append(g)
        self.c.setSubject("Kobra X print plan, hardware tests, assembly and simulation")

    def text(self, x, top, s, size=10.5, font=REG, color=INK, align="left", max_width=None):
        width = stringWidth(s, font, size)
        x -= width if align == "right" else width / 2 if align == "center" else 0
        if (
            x < L - 0.1
            or x + width > R + 0.1
            or top + size > H - 15
            or (max_width and width > max_width + 0.1)
        ):
            raise ValueError((self.count, x, top, s, width))
        self.c.setFillColor(HexColor(color))
        self.c.setFont(font, size)
        self.c.drawString(x, H - top - size * 0.78, s)

    def para(self, x, top, width, message, size=10.6, lead=14.2, color=MUTED, bold=False):
        face = BOLD if bold else REG
        lines = simpleSplit(message, face, size, width)
        for s in lines:
            self.text(x, top, s, size, face, color, max_width=width)
            top += lead
        return top

    def box(self, x, top, w, h, color, r=0):
        self.c.setFillColor(HexColor(color))
        self.c.roundRect(x, H - top - h, w, h, r, stroke=0, fill=1)

    def rule(self, x, top, x2, top2, color=GREY, line_width=0.7):
        self.c.setStrokeColor(HexColor(color))
        self.c.setLineWidth(line_width)
        self.c.line(x, H - top, x2, H - top2)

    def page(self, section, title, subtitle, size=28):
        if self.count:
            self.c.showPage()
        self.count += 1
        anchor = f"s{self.count}"
        self.c.bookmarkPage(anchor)
        self.c.addOutlineEntry(title, anchor, level=0, closed=False)
        self.box(L, 28, 11, 11, TEAL, 2.5)
        self.text(
            L + 18,
            29,
            ("DESKARM TALON     /     BUILD GUIDE"),
            9,
            BOLD,
            TEAL,
        )
        self.text(R, 29, section.upper(), 9, BOLD, MUTED, "right")
        self.rule(L, 50, R, 50)
        self.text(L, 66, title, size, BOLD)
        y = self.para(L, 66 + size + 9, B, subtitle, 11.2, 14.8)
        self.rule(L, 750, R, 750)
        self.text(
            L,
            760,
            "DESKARM     /     PLA + TPU PROTOTYPE"
            if self.page_count == 1
            else "DESKARM     /     PLA + PETG + TPU PROTOTYPE",
            8.2,
            BOLD,
            MUTED,
        )
        self.text(
            R, 760, f"{self.count:02d}    /    {self.page_count:02d}", 8.5, MONO, TEAL, "right"
        )
        return y

    def steps(self, top, items, max_y=674, gap=9, size=10.6, lead=14.1):
        for identifier, message in items:
            self.text(L, top + 1, identifier, 10, MONO, TEAL)
            self.c.setLineWidth(0.75)
            top = self.para(L + 62, top, B - 62, message, size, lead, INK)
            top += gap
        if top - gap > max_y:
            raise ValueError(f"page {self.count} steps end at {top - gap:.1f}, past {max_y}")
        return top

    def notice(self, title, text, warning=False, top=680):
        bg, fg = (WARM, EMBER) if warning else (MINT, TEAL)
        self.box(L, top, B, 735 - top, bg, 6)
        self.text(L + 13, top + 9, title, 10.2, BOLD, fg)
        end = self.para(L + 13, top + 24, B - 26, text, 10.25, 12.8, INK)
        assert end <= 735.1, (end, title)

    def table(self, top, cols, headings, rows, height=21.5):
        self.box(L, top, B, 21.5, INK, 4)
        edges = list(cols) + [B]
        for i, name in enumerate(headings):
            self.text(
                L + cols[i] + 7,
                top + 6.8,
                name.upper(),
                8.1,
                BOLD,
                WHITE,
                max_width=edges[i + 1] - edges[i] - 10,
            )
        top += 21.5
        for k, row in enumerate(rows):
            if k % 2 == 0:
                self.box(L, top, B, height, "#f1f5f4")
            for i, val in enumerate(row):
                self.text(
                    L + cols[i] + 7,
                    top + (height - 9.7) / 2,
                    val,
                    9.7,
                    BOLD if not i else REG,
                    TEAL if not i else INK,
                    max_width=edges[i + 1] - edges[i] - 9,
                )
            top += height
        self.rule(L, top, R, top)
        return top

    def contour(self, obj, x, y, scale, color, side=True, line=INK, lw=0.55):
        """Draw at the projected frame origin. Occlusion order is selected by the caller."""
        cross = (
            (obj.rotate((-90, 0, 0)) if side else obj).project() if hasattr(obj, "project") else obj
        ).simplify(0.055)
        path = self.c.beginPath()
        for ring in cross.to_polygons():
            if len(ring) < 3:
                continue
            points = np.c_[x + ring[:, 0] * scale, H - y + ring[:, 1] * scale]
            path.moveTo(*points[0])
            for v in points[1:]:
                path.lineTo(*v)
            path.close()
        self.c.setLineJoin(1)
        self.c.setLineWidth(lw)
        self.c.setFillColor(HexColor(color))
        self.c.setStrokeColor(HexColor(line))
        self.c.drawPath(path, fill=1, stroke=1, fillMode=0)

    def titlebar(self, top, title):
        self.text(L, top, title, 13.4, BOLD)
        self.rule(L, top + 20, R, top + 20)
        return top + 30

    def tag(self, x, y, t):
        self.c.setFillColor(HexColor(TEAL))
        self.c.circle(x, H - y, 9.5, fill=1, stroke=0)
        self.text(x, y - 3.4, t, 8.8, BOLD, WHITE, "center")

    def cover(self):
        self.page(
            "01   /   Overview",
            "Deskarm Talon",
            (
                "Long white links, a black edge mount and a single moving hook. Two matching TPU sleeves form the rounded ends. Try one on the small test tongue before printing the fingers."
            ),
        )
        self.box(L, 145, B, 314, "#f2f6f6", 6)
        t = frames(REACHING)
        layer = []
        for p, g in zip(self.ck.info, self.ck.shapes):
            b = p["body"]
            shape = g.transform(t[b][:3])
            bd = shape.bounding_box()
            color = (
                "#ffffff"
                if p["name"].startswith(("06_", "07_"))
                else "#51b99e"
                if p["name"] in ("grip_liner", "tap_bumper", "38_round_tip_TPU")
                else "#abc1c5"
                if p["name"].endswith(("head", "heads", "horn"))
                else "#3f545d"
                if p["file"].startswith("print")
                else "#91a6ac"
            )
            # Orthographic silhouettes of each CAD part, with the outside cover on top.
            order = -bd[1] + (40 if color == "#ffffff" else 0)
            if color == "#91a6ac":
                order -= 12
            if p["name"].endswith(("heads", "head")):
                order += 2
            layer.append((order, shape, color))
        x0, y0, scale = (118, 386, 0.50)
        self.box(x0 - 38 * scale, y0, 202, 12, "#dbe4e4")
        for _, g, color in sorted(layer, key=lambda x: x[0]):
            self.contour(g, x0, y0, scale, color, lw=0.37)
        for j, x, y in (
            ("J1", 78, 358),
            ("J2", 148, 315),
            ("J3", 55, 190),
            ("J4", 176, 167),
            ("J5", 228, 230),
            ("J6", 260, 173),
        ):
            self.tag(x, y, j)
        self.text(327, 168, "Servo assignments", 15, BOLD)
        for i, (n, motion, motor) in enumerate(
            [
                ("J1", "Base yaw", "HM"),
                ("J2", "Shoulder pitch", "HM"),
                ("J3", "Elbow pitch", "HM"),
                ("J4", "Wrist pitch", "HM"),
                ("J5", "Wrist roll", "H"),
                ("J6", "Hook pivot", "H"),
            ]
        ):
            y = 203 + i * 24
            self.text(327, y, n, 10, MONO, TEAL)
            self.text(356, y, motion, 11, REG)
            self.text(549, y, "HX-35" + motor, 10, BOLD, MUTED, "right")
            self.rule(327, y + 16, 549, y + 16)
        self.para(
            327,
            363,
            214,
            "Pitch tips a held object. Roll twists it around the tool shaft. The wrist has no separate left-right swivel. A sideways hold needs space to swing.",
            10.7,
            14,
            INK,
        )
        self.text(148, 436, "SIDE ELEVATION   /   CABLES OMITTED", 8, BOLD, MUTED)
        for i, (metric, desc) in enumerate(
            (
                (f"{UPPER:g} + {FORE:g} mm", "AXIS SPACING"),
                ("26.5 mm", "WAIST IN SIDE VIEW"),
                ("2 to 48 mm", "NOMINAL OPENING"),
            )
        ):
            x = L + i * 183
            self.text(x, 480, metric, 18, BOLD)
            self.text(x, 508, desc, 8.5, BOLD, TEAL)
        self.steps(
            547,
            [
                (
                    "FIRST",
                    "Measure the desk, then print 00_first_fit. Confirm the metal discs, rear mounting points and plug clearances before printing the rest.",
                ),
                (
                    "NEXT",
                    (
                        "Try the 00g tongue and one TPU sleeve. Dry-fit the small PETG adjusters and check the screws before starting the nine-hour saddle. See pages 3 to 5."
                    ),
                ),
                (
                    "MODEL",
                    (
                        "Open Deskarm-Talon.html and choose Close to compare a straight pickup with a tilted pickup. The neutral opening between the sleeves is 24 mm."
                    ),
                ),
            ],
            gap=11,
        )
        self.notice(
            "Prototype for fit testing",
            "Dimensions and motion have been checked digitally. There is no measured load rating, durability test or powered hardware validation. Keep the arm supported and unpowered during assembly.",
            True,
        )

    def coupons(self):
        self.page(
            "02   /   Fit first",
            "Print the checks first",
            "Print 00_first_fit at actual size. A good fit means the parts seat by hand without springing a plate, binding a shaft or pulling a connector sideways.",
        )
        self.box(L, 147, B, 128, "#f2f6f6", 5)
        for name, x, y, k in (
            ("00a_horn", 78, 201, 2.25),
            ("00b_back", 171, 201, 2.15),
            ("00c_gauge", 289, 201, 2.02),
            ("00d_wire", 392, 201, 2.35),
            ("00f_edge", 502, 201, 1.04),
        ):
            m = solid("print/stl/" + name + ".stl")
            self.contour(m, x, y, k, "#bfdad7", name == "00e_stud")
            if name == "00c_gauge":
                self.contour(m.slice(10), x, y, k, "#498083", False)
            self.text(x, 248, name[:3], 11, MONO, TEAL, "center")
        self.steps(
            294,
            [
                (
                    "00a",
                    "Try a drive disc and a passive disc. The four 2.45 mm clearance holes are on a 14 mm bolt circle. Check the 7.7 mm centre opening. Confirm every screw starts straight.",
                ),
                (
                    "00b",
                    "Try both HX-35H backs. The four rear mount centres form a 20.5 × 24.5 mm rectangle. Fit the actual plugs and check the raised panel and unused rear boss. Leave off the rear disc.",
                ),
                (
                    "00c",
                    "One notch checks 40.50 mm between both HM horn faces. Two notches check 35.50 mm from the H rear mounting land to the front drive disc. Measure with calipers too. The printed gauge has its own error.",
                ),
                (
                    "Holes",
                    "The four small holes in 00c, in increasing order, are 1.72 and 2.45 mm for M2, then 2.62 and 3.45 mm for M3. Test the pilot and clearance fits on scrap before starting a screw in a load-bearing print.",
                ),
                (
                    "00d",
                    (
                        "Pass each actual servo connector through the rounded opening separately. This copies the 10.5 × 15 mm window in the wrist band. Check latches and cable bends. Never pull on individual wires."
                    ),
                ),
                (
                    "00f",
                    "Check 12–32 mm thickness, 68 mm on top and 42 mm below. Try a nut in the hex, a button head in the small round hole and a washer in the larger one. Measure each with calipers too.",
                ),
                (
                    "Later",
                    "After printing plates 03 to 06, try 09, 25 and 06 on an HM. Check plug clearance in the 8 mm space past the socket. Try 12 and 36 separately on an H.",
                ),
            ],
            size=10.8,
            lead=14.1,
            gap=10.5,
        )
        self.notice(
            "Check the exact revision",
            "The H single-disc stack and rear mounting depth are provisional. If the coupons disagree with the hardware, correct the matching features in CAD. Scaling a whole bracket moves the holes.",
            True,
        )

    def plates(self):
        info = json.loads((ROOT / "sim/slice.json").read_text())["plates"]
        primary = [row for name, row in info.items() if name != "04_claw_only"]
        grams = sum(row["grams"] for row in primary)
        seconds = sum(
            int(n) * {"h": 3600, "m": 60, "s": 1}[u]
            for row in primary
            for n, u in re.findall(r"(\d+)([hms])", row["time"])
        )
        hours, minutes = divmod(round(seconds / 60), 60)
        self.page(
            "03   /   Kobra X",
            "Alternative split layout",
            f"Use this split set OR the seven Packed projects in the assembly book. Open Kobra-X files as projects at 100% with a 0.4 mm nozzle. The first {len(primary)} rows use about {grams:.0f} g in {hours} h {minutes} min.",
        )
        rows = []
        uses = {
            "00_first_fit": "Horn, H back, height, cable and desk gauges",
            "00_tip_fit": "00g test tongue for one sleeve",
            "00_petg_adjusters": "Pad 33, riser 34 and two wheels 35",
            "01_tpu_liners": "39 and 40 desk liners, four 41 cable ties",
            "01_petg_saddle": "32 only. Check the adjusters first.",
            "01_black_base": "01 and optional 31",
            "02_black_turntable": "02, two 03 and one combined 04",
            "03_black_joints": "Two 08 wrist sides and two 09 sockets",
            "04_black_claw": "11, 12, 29, 36 and 37",
            "04_tpu_tips": "Two identical 38 sleeves, openings down",
            "05_black_trim": "23, three 25 and optional 30",
            "06_white_channels": "06 L/R and 07 L/R, ribs up",
            "07_white_practice": "Optional 24 mm cube",
            "04_claw_only": "Upgrade only. Repeats 36 and 37 from plate 04.",
        }
        assert set(uses) == set(info)
        for name, item in uses.items():
            report = info[name]
            rows.append((name, item, f"{report['grams']:.1f} g", report["time"]))
        end = self.table(
            149,
            [0, 122, 384, 455],
            ["Plate", "Contents", "Filament", "Estimate"],
            rows,
            height=17.5,
        )
        self.steps(
            end + 23,
            [
                (
                    "PLA",
                    "Use a 0.4 mm nozzle, 0.20 mm layers, four walls, five top and bottom layers and 30% gyroid. Use 20% for the black base plate and 15% for the practice cube.",
                ),
                (
                    "PETG",
                    "Use six walls, six top and bottom layers and 50% gyroid. The broad C face of 32 stays flat on the bed so continuous perimeters wrap around both jaws. Inspect the inside radii.",
                ),
                (
                    "Links",
                    (
                        "Print the four white sides flat, with the raised keys facing up. The longest piece is 239 mm. Do not shrink it or let the slicer rotate it upright. Keep each matched pair flat as it cools."
                    ),
                ),
                (
                    "Slice",
                    (
                        "Support 00g and both fingers. Leave screw holes clear on 12, 29 and 37. Keep partial bridges on 06, 07, 08 and 37. Use 95A on both TPU plates. Choose one black 04."
                    ),
                ),
            ],
            gap=11,
        )
        self.notice(
            "Check before stacking",
            "Remove strings and first-layer flare. Discard warped parts, split layers or loose fits. Keep the thrust faces of 01, 02 and 04 flat. Mass and print times are local slicer estimates.",
        )

    def supplies(self):
        self.page(
            "04   /   Hardware",
            "Sort the screws",
            "Three screw sizes cover the printed joints. Measure length from under the head. Use unflanged button heads within Ø5.7 × 1.65 mm for M3 and Ø3.8 × 1.4 mm for M2.",
        )
        end = self.table(
            149,
            [0, 146, 188],
            ["Fastener", "Qty", "Where it goes"],
            [
                (
                    "M2 × 6 low",
                    "36",
                    "4 per disc. 4 each on 04, 11, 37 and 8 per pair on 06, 07, 08.",
                ),
                ("M3 × 10 button", "18", "6 ring, 4 straps, 4 keys and 4 wrist sides"),
                ("M3 × 25 button", "10", "4 deck to 32, 4 hand through 36 and 29, 2 pad studs"),
                (
                    "M3 nuts / washers",
                    "8 / 10",
                    "4 pairs at deck. Each adjuster uses 2 nuts and 3 washers.",
                ),
                (
                    "Servo mount screws",
                    "20",
                    "Four per case on J2 to J6. Match actual accessory threads.",
                ),
                ("Optional M3 × 25", "+2", "Electronics pod to 32. 12 in all with the pod."),
            ],
            height=24,
        )
        self.steps(
            end + 19,
            [
                (
                    "Horns",
                    "Check the servo bags for six metal drive discs, three passive discs and supports for J2 to J4, and nine centre retainers. Metal horns may be sold separately. Confirm the M2 threads on the actual discs with 00a.",
                ),
                (
                    "M2 fit",
                    "The 3.50 to 3.55 mm seats leave 2.45 to 2.50 mm in the disc. Check actual thread depth with power disconnected. Clear any sag in the recesses. Keep the screw tips clear of the case.",
                ),
                (
                    "Fit test",
                    "Print 00a first. Check M2 access with a slim shaft (Ø4 mm or less, 70 mm long). For the M3 buttons use a 2 mm hex key or a driver with 80 mm of reach and a slim handle. Stop for cracks, whitening or play.",
                ),
                (
                    "Pod",
                    "The optional tray and lid retain a 42 × 33 × 15 mm board without PCB screws. Check the four corners for bare board. Support the cables separately.",
                ),
                (
                    "Clamp",
                    "Use fully threaded M3 × 0.5 screws, plain nuts 5.5 mm across flats and 2.4 mm high, and 3.2 × 7 × 0.5 mm flat steel washers. Check the fit on 33, 34 and both wheels before printing 32.",
                ),
                (
                    "Liners",
                    "Print the two 1.6 mm contact faces, locator pegs and end clips in 95A, the same TPU as the fingertips. Desk faces print flat on the bed. Test on a spare solid edge for slip and marking.",
                ),
                (
                    "Wires",
                    "Allow a loose loop at every pivot. Check actual connector width, cable length and current capacity. Route leads before closing any bracket that traps a plug.",
                ),
            ],
            gap=10,
        )
        self.notice(
            "Before fitting any horn",
            "Identify and centre each unloaded motor separately per Hiwonder. Record ID, direction and limits. Disconnect power. Leave case closure screws in place. Check accessory threads and depth.",
            True,
        )

    def edge(self):
        self.page(
            "05   /   Edge mount",
            "Fit the saddle",
            "At the desk edge, place the yaw axis 38 mm in from a straight, square edge. Use the full-size footprint sheet for clearance and remove it before mounting.",
        )
        self.box(L, 149, B, 219, "#f2f6f6", 5)
        x, y, k = 196, 224, 1.50
        self.box(x - 38 * k, y, 138, 20 * k, "#e3cfb3")
        side = [
            ("30_bus_lid", "#d0dcdd"),
            ("31_bus_tray", "#6f8b93"),
            ("32_saddle", "#3d545e"),
            ("01_deck", "#d1dcdd"),
            ("39_upper_liner", "#43a99a"),
            ("33_pad", "#506b76"),
            ("40_lower_liner", "#43a99a"),
            ("34_riser", "#91a7b1"),
            ("pad_stud", "#b5c7d1"),
            ("pad_lock_washer", "#ffffff"),
            ("pad_nut", "#d1e3e9"),
            ("jack_washer", "#ffffff"),
            ("35_wheel", "#277968"),
        ]
        for n, color in side:
            obj = self.db["base/" + n][0]
            if n == "01_deck":
                obj = obj.trim_by_plane((0, 0, -1), -36)
            if n == "pad_stud":
                obj = obj.trim_by_plane((0, 0, -1), 29.6).trim_by_plane((0, 0, 1), -39.6)
            self.contour(obj, x, y, k, color)
        for a, b, xx, yy, number in [
            (74, 279, 76, 269, "30"),
            (84, 188, 117, 212, "32"),
            (226, 254, 192, 262, "33"),
            (220, 303, 188, 291, "34"),
            (250, 279, 194, 280, "35"),
            (279, 178, 254, 185, "01"),
        ]:
            self.rule(a, b, xx, yy, TEAL, 0.95)
            self.tag(a, b, number)
        self.text(219, 235, "DESK", 8.5, BOLD)
        self.text(68, 342, "SIDE VIEW    /    20 mm TOP WITH RISER", 8.4, BOLD, MUTED)
        self.text(312, 170, "One stack per side", 14, BOLD)
        self.text(312, 193, "FROM THE DESK DOWN", 8.3, BOLD, TEAL)
        for i, (num, label) in enumerate(
            [
                ("40", "TPU cover over both heads"),
                ("M3 × 25", "Button head on washer"),
                ("33", "Pad, recesses upward"),
                ("Fixed", "Washer and snug nut"),
                ("35", "Wheel around second nut"),
                ("Bearing", "One flat washer"),
                ("34", "Riser only below 22 mm"),
                ("32", "Lower jaw with tail holes"),
            ]
        ):
            self.text(312, 212 + i * 17.1, num, 9.8, BOLD, TEAL)
            self.text(376, 212 + i * 17.1, label, 9.8, REG)
        self.steps(
            382,
            [
                (
                    "01 + 32",
                    "Clear droop and test one nut in all four hex pockets. Fit four nuts, washers and M3 × 25 screws. Aim the deck exit at the spine. Seat 39 in the pockets. The liner must lie flat.",
                ),
                (
                    "33 + 40",
                    "Fit a washer and M3 × 25 in each well of 33. Add a washer and nut below. Use 35 as a socket with its hex face toward 33. Snug the nuts. Both studs must stay fixed. Clip 40 over the heads.",
                ),
                (
                    "34",
                    "For a 12 to under 22 mm top, seat 34 pins down in 32. For 22 to 32 mm, omit 34. Place a flat washer over each tail hole on the working surface.",
                ),
                (
                    "35 × 2",
                    "Set both wheels on the washers, wide relief up. Drop a nut into each hex. Lower 33 and turn the wheels alternately to start both studs. Both nuts must sit on steel and both tails must enter the guides.",
                ),
                (
                    "Fit",
                    "Set the gap 0.5–1 mm over desk thickness. Slide on, then alternate small fingertip turns to even contact. For removal, back off at most two turns from light contact. Stop if either stud spins or a wheel rubs.",
                ),
                (
                    "30 + 31",
                    "Optional. Seat the unpowered board and leads in 31. Close 30 gently. Check plugs, solder and bend space. With USB and power down, use two M3 × 25 into the spine.",
                ),
            ],
            size=10.35,
            lead=13.15,
            gap=7,
        )
        self.notice(
            "Test the empty mount first",
            "Use a solid, supported edge. Check for slip, rocking and marks with power off. Unload and check the nuts beneath 40 after one day and after each removal. Stop for movement or cracks.",
            True,
        )

    def yaw(self):
        self.page(
            "06   /   Base and shoulder",
            "Build from the centre out",
            "The two HX-35HM motors sit at right angles. J1 points up. The shoulder socket and the turntable are one print, so install the keeper and the four disc screws before J2.",
        )
        self.box(L, 149, B, 205, "#f2f6f6", 5)
        for i, (n, x, label, caption, color) in enumerate(
            [
                ("base/01_deck", 126, "01", "Drop in J1", "#abc0c6"),
                ("base/02_ring", 303, "02", "Counterbores up", "#6bb8ae"),
                ("turret/04_turntable", 483, "04", "Keep tower empty", "#9ab3be"),
            ]
        ):
            g = self.db[n][0]
            k = 1.58
            self.contour(g.slice([59.25, 76.8, 65.5][i]), x, 233, k, color, False)
            if i == 2:
                self.contour(g.slice(99), x, 233, k, "#5a7a84", False)
            if i == 0:
                for strap in self.db["base/03_yaw_strap"]:
                    self.contour(strap.slice(63.45), x, 233, k, "#45968f", False)
            self.tag(x - 43, 322, label)
            self.text(x - 26, 318, caption, 10, BOLD)
        self.steps(
            374,
            [
                (
                    "J1",
                    "Pass leads one at a time through the low rear exit. Connect the centred J1 before lowering it. The long tail faces the desk edge, ports down, drive shaft up. Leave off the lower disc.",
                ),
                (
                    "03",
                    "Fit both straps over the fixed rails with the factory screw heads in the cutouts. Seat all four M3 × 10 button heads below the strap surfaces. Keep wires clear of the moving disc.",
                ),
                (
                    "02 + 04",
                    "Install and retain the J1 metal horn. Lower 02 over the bare shoulder tower, pockets facing up. Set 04 on the horn and the six bearing pads. Fit four M2 × 6 down the open tower with a slim driver at least 70 mm long and ideally Ø4 mm or less.",
                ),
                (
                    "02",
                    "Fit six M3 × 10 low screws evenly around the ring. Check for rocking or drag. A nominal 0.55 mm vertical gap over the rim leaves the rotor free. Never use screws to draw down a warped disc.",
                ),
                (
                    "J2",
                    "Slide the centred HM in tail first with the ports toward +Y. Add crown 25 over the motor nose. Secure it with the two front accessory screws and add the rear pair. Fit the active and passive discs with their own retainers.",
                ),
                (
                    "Lead",
                    "Run a slack loop from the low exit up the outside of the pedestal to J2. Keep clear of the ring, the shoulder and the desk edge. From behind the arm looking onto the desk, +Y points left.",
                ),
            ],
            gap=10.5,
        )
        self.notice(
            "If the ring will not go over the shoulder",
            (
                "Remove the shoulder motor, crown, links and cables before lowering 02 over 04. Install the motor only after 04 is fastened and 02 captures the rim."
            ),
        )

    def links(self):
        self.page(
            "07   /   Upper arm and forearm",
            "Seat the keys before tightening",
            (
                "Each mirrored pair has a long outer rib and a shorter rib inside the bend. The dimensions below run between joint centres. The printed pieces are shorter."
            ),
        )
        self.box(L, 147, B, 215, "#f2f6f6", 5)
        for i, (b, label, part, length) in enumerate(
            [
                ("upper", "06   UPPER", "06_upper_L", UPPER),
                ("fore", "07   FOREARM", "07_forearm_L", FORE),
            ]
        ):
            y = 207 + i * 92
            self.text(51, y - 21, label, 9.3, BOLD, TEAL)
            self.text(51, y - 3, f"{length} mm", 12.7, BOLD)
            x, k = (154, 1.48)
            for name, col in [
                ("09_socket", "#8198a1"),
                ("25_crown", "#42636e"),
                (part, WHITE),
            ]:
                self.contour(self.db[b + "/" + name][0], x, y, k, col)
            for a in [0, length]:
                self.rule(x + a * k - 7, y, x + a * k + 7, y, "#18aa96", 0.95)
                self.rule(x + a * k, y - 7, x + a * k, y + 7, "#18aa96", 0.95)
            self.tag(x + (length - 50.5) * k, y, "M3")
        self.text(
            53,
            342,
            ("WHITE CHANNELS    /    AXES IN GREEN    /    KEY UNDER EACH M3 HEAD"),
            8,
            BOLD,
            MUTED,
        )
        self.steps(
            385,
            [
                (
                    "J3, J4",
                    "Seat each centred HM in 09. Tail first, smooth drive face toward -Y, ports toward +Y. Put on 25 with the front pair of mounting screws, then install the rear pair, leads, both horns and centre retainers.",
                ),
                (
                    "06",
                    "Keep the elbow open. Join J2 to J3 with the 191 mm pair. Fit L on the port side and R on the drive side. Keep both slotted edges outside the bend. Press both bosses onto their discs and both keys flat against 09.",
                ),
                (
                    "Fasten",
                    "Check that each screw slides through the loose plate and sits flat. Start four M2 × 6 into each horn and one M3 × 10 through each key. Check full seating, then snug evenly.",
                ),
                (
                    "07",
                    (
                        "Fit the 239 mm pair from J3 to J4 in the same orientation. Short ribs face the bend. Support the arm until both sides are secure."
                    ),
                ),
                (
                    "Leads",
                    (
                        "Pass two 41 ties per link through the slots. Pull the tail through its eye loosely, leaving slack at each pivot. Check bends and plug engagement."
                    ),
                ),
            ],
            gap=10,
        )
        self.notice(
            ("Check the narrow gap at the elbow"),
            (
                "07 passes inside 06 with 1.25 mm per side in CAD. Keep leads outside the bend. With power off and the arm supported, check for rubbing or pinching. Never force the fold."
            ),
        )

    def hand(self):
        self.page(
            "08   /   Hand and wrist",
            "Build the hand off the arm",
            "J5 rotates its case around a fixed horn. J6 swings one hook. The other finger and its motor cradle print together. Build these parts in order to keep the screwdriver paths open.",
        )
        self.box(L, 145, B, 191, "#f2f6f6", 5)
        x, y, k = (96, 240, 2.12)
        for b, n, col in [
            ("wrist", "11_yoke", "#a6bdc3"),
            ("hand", "12_roll_cup", "#42606c"),
            ("hand", "23_collar", "#8ca5ad"),
            ("hand", "29_band", "#8ca5ad"),
            ("hand", "36_cradle", "#466470"),
            ("hand", "J6_HX-35H", "#abbfc4"),
            *([("hand", "38_round_tip_TPU", "#62bd77")]),
        ]:
            self.contour(self.db[b + "/" + n][0], x, y, k, col, False)
        for n, col in [
            ("37_hook", "#476572"),
            ("38_round_tip_TPU", "#62bd77"),
        ]:
            g = self.db["hook/" + n][0].transform(swing(0)[:3])
            self.contour(g, x, y, k, col, False)
        for xx, yy, t in [
            (144, 163, "11"),
            (202, 163, "12"),
            (252, 163, "29"),
            (331, 312, "36"),
            (355, 163, "37"),
        ]:
            self.tag(xx, yy, t)
        self.rule(458, 276, 480, 276, TEAL)
        self.text(487, 265, "38", 10, BOLD, TEAL)
        self.text(487, 279, "TPU sleeve", 10, BOLD, TEAL)
        self.text(51, 320, "TOP VIEW   /   NEUTRAL", 8, BOLD, MUTED)
        self.steps(
            354,
            [
                (
                    "J5",
                    "Check for 7.5 mm of clear depth in all four blind holes on 12. Insert centred J5, drive toward the wrist. Fit four rear case mounts, plugs, drive disc and retainer. Slip 23 over the disc.",
                ),
                (
                    "11",
                    "Fit trim 23 on its lips. Omit it if it is loose or can rub. Fasten 11 to the horn with four M2 × 6. Check all four yoke and four rear screws before access closes.",
                ),
                (
                    "29 + 36",
                    "Clear the screw reliefs in 29. Pass the plugs through its 10.5 × 15 mm window. With 36 empty, use the fixed finger channel to drive four M3 × 25 through 36 and 29 into 12.",
                ),
                (
                    "J6",
                    "Lower centred J6 into 36, shaft up. Fit four rear mounts below. Route the J5 lead externally to J6. Fit the drive disc and retainer. Check all four pockets in 37 are clear, then attach it with four M2 × 6.",
                ),
                (
                    "Contact",
                    "Try 38 on 00g first. Clean both faces of each tongue. Flip one sleeve so both long edges face inward. Slide along the finger until the snaps seat. Check the neutral 24 mm opening.",
                ),
                (
                    "08",
                    "Fit the two 08 plates. Use four M2 × 6 per J4 horn face and two M3 × 10 per side into 11. Support the hand while checking cable travel and clearance around the offset roll axis.",
                ),
            ],
            size=10.5,
            lead=13.9,
            gap=9.4,
        )
        self.notice(
            "One bend per finger, one pivot for the claw",
            "Keep both 0.7 mm bumps on each tongue intact. The opening between the seated sleeves ranges from 2 to 48 mm in CAD. Check for slip before use. Small contacts can let an object twist.",
        )

    def bench(self):
        self.page(
            "09   /   Commissioning",
            "Check the build in stages",
            (
                "Distances assume a simulated 7 g cube on a clear desk. The axis is 38 mm inside the clamped edge. Leave room around both knuckles and the full sweep of the arm."
            ),
        )
        end = self.table(
            146,
            [0, 123, 259],
            ["From pivot", "From edge, straight", "Use in the model"],
            [
                ("80 mm", "118 mm", "26° inward lean for close pickup"),
                ("160 mm", "198 mm", "Straight down for close pickup"),
                ("300 mm", "338 mm", "Practice transfer station"),
                ("450 mm", "488 mm", "Slow vertical pick and lift, little torque reserve"),
                ("500 mm", "538 mm", "20° outward tilt, little torque reserve"),
            ],
            height=23.5,
        )
        self.steps(
            end + 21,
            [
                (
                    "1",
                    "With power off, support each link. Inspect the mount, seats and leads. Look for pinching, damaged insulation, layer splits and loose sleeves. Never force a servo through resistance.",
                ),
                (
                    "2",
                    "Verify that each motor matches the ID and centre marks recorded before assembly. The two models have different position scales. Never copy raw counts between H and HM.",
                ),
                (
                    "3",
                    "Verify supply voltage and polarity. The 12 V, 5 A adapter is for a single unloaded test here. The board manual does not establish a six-axis current rating. Confirm the complete power path, wiring and protection before joint operation.",
                ),
                (
                    "4",
                    "Use a reachable hardware power disconnect and a mechanical rest for the arm. Gravity can drop a joint when power is removed. Clear the swept area and keep people, screens and cables away from the jaws.",
                ),
                (
                    "5",
                    "Begin in simulation with the light cube. A future hardware test needs calibration, limited speed and force, guarded travel and supervision. Try a sacrificial key fixture away from the computer. A real keyboard needs its own contact stop.",
                ),
            ],
            gap=10,
        )
        self.text(L, 630, "Manufacturer references", 10.5, BOLD)
        x = L
        for name in ["HX-35HM", "HX-35H", "BusLinker V3", "Kobra X"]:
            self.text(x, 651, name, 10.5, BOLD, TEAL)
            w = stringWidth(name, BOLD, 10.5)
            self.c.linkURL(LINKS[name], (x, H - 663, x + w, H - 648), relative=0, thickness=0)
            x += w + 23
        self.notice(
            "Stay within the verified stage",
            (
                "This is an untested physical prototype. The rigid model omits wiring drag, flex, heat and power limits. It cannot establish payload or clamp strength. The six motors have no hardware control path here."
            ),
            True,
        )


def make():
    guide = Guide(PATH)
    for page in (
        guide.cover,
        guide.coupons,
        guide.plates,
        guide.supplies,
        guide.edge,
        guide.yaw,
        guide.links,
        guide.hand,
        guide.bench,
    ):
        page()
    guide.c.save()
    print(PATH)


if __name__ == "__main__":
    make()
