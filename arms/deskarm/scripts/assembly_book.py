"""Make an illustrated, offline Talon build book from the released parts and pose data."""

from __future__ import annotations

import hashlib
import json
import re
from collections import Counter
from functools import lru_cache
from pathlib import Path

import numpy as np
from reportlab.lib.colors import HexColor
from reportlab.lib.pagesizes import landscape, letter
from reportlab.lib.utils import ImageReader, simpleSplit
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.ttfonts import TTFont
from reportlab.pdfgen.canvas import Canvas

from cad.channel import cable_slots
from deskarm.geometry import EXAMPLE, REACHING, ROOT, frames

from .book_art import DB, ICONS, TRAY_MATES, draw_scene, mesh

PAGES = Path(__file__).parent / "instructions"
STEPS = json.loads((PAGES / "steps.json").read_text())
OUTPUT = ROOT / "output/pdf/Assembly-book.pdf"
CHAPTERS = {
    "edge": "Desk mount",
    "tower": "Base & shoulder",
    "links": "White links",
    "hand": "Wrist & claw",
}
TOTAL = sum(map(len, STEPS.values()))
W, H = landscape(letter)
NAVY = "#102c3e"
GREY = "#536977"
TEAL = "#00766e"
SEA = "#068e86"
ORANGE = "#ec5228"
GOLD = "#ec9a16"
LINE = "#cfdee1"
TINT = "#ecf5f4"
PAPER = "#ffffff"
LIGHT = "#f3f6f8"


def fonts():
    file = Path("/System/Library/Fonts/Avenir Next.ttc")
    if not file.exists():
        return ("Helvetica", "Helvetica-Bold", "Helvetica-Bold", "Helvetica-Bold")
    for name, x in zip(("TalonText", "TalonMedium", "TalonBold", "TalonHeavy"), (5, 2, 0, 8)):
        pdfmetrics.registerFont(TTFont(name, str(file), subfontIndex=x))
    return ("TalonText", "TalonMedium", "TalonBold", "TalonHeavy")


REG, MID, BOLD, HEAVY = fonts()


def colour(x):
    return HexColor(x)


@lru_cache(None)
def icon(key, label=""):
    if isinstance(key, str):
        key = key.removeprefix("reuse_")
    i = ICONS.get(key, key)
    view = [0.68, -1, 0.8]
    if i in (38, 37, 40, 56, 58, 59, 60, 61, 92):
        view = [-0.8, -1, 0.74]
    if i in (51, 54):
        view = [0.32, -1, 0.68]
    if i in ("M3x10", "M3x25", "M2x6", "case", "retainer"):
        view = [-0.48, -1, 0.69]
    if i in (130, 7, 8):
        view = [0.5, -0.85, 1]
    keys = [i, *TRAY_MATES.get(i, [])]
    extras = {
        "Pad assembly": [5, 8, *range(9, 13), *range(16, 20)],
        "Clamp assembly": [0, *range(4, 35)],
        "Closed pod": [37, 38, *range(40, 47)],
        "J3 unit": [48, 50, *range(76, 84), 116],
        "J4 unit": [49, 53, *range(84, 92), 117],
        "Finished claw": [
            58,
            59,
            60,
            61,
            *range(92, 102),
            118,
            119,
            120,
            122,
            124,
            126,
            *range(128, 140),
        ],
    }
    keys = extras.get(label, keys)
    if label == "Pad assembly":
        view = [0.8, -1, 0.27]
    if label == "Closed pod":
        view = [-1, 0.4, -0.7]
    if label == "Clamp assembly":
        view = [1, -1, 0.36]
    if key == "drive":
        view = [0.3, -1, 1.6]
    img = draw_scene({k: (0, 0, 0) for k in keys}, view, {}, 68, 48, mode="tray", density=4)[0]
    return ImageReader(img)


class Book:
    def __init__(self, path=OUTPUT, density=3):
        self.c = Canvas(str(path), pagesize=(W, H), invariant=True, pageCompression=1)
        self.c.setTitle("Talon  /  Illustrated assembly")
        self.c.setAuthor("Deskarm")
        self.c.setSubject("44 illustrated steps for the Talon robot arm and its gripper")
        self.c.setCreator("Deskarm · Assembly drawings")
        self.pg = 0
        self.density = density
        self.hardware = Counter()
        self.shown = set()

    def text(self, x, y, t, size=12, font=REG, fill=NAVY, align="left", width=None):
        t = str(t)
        if width and pdfmetrics.stringWidth(t, font, size) > width:
            size *= width / pdfmetrics.stringWidth(t, font, size)
            if size < 8.7:
                raise ValueError(("text too small", t, size))
        self.c.setFont(font, size)
        self.c.setFillColor(colour(fill))
        a = {
            "left": self.c.drawString,
            "centre": self.c.drawCentredString,
            "right": self.c.drawRightString,
        }[align]
        a(x, H - y - 0.78 * size, t)

    def para(self, x, y, w, t, size=13, leading=17, font=REG, fill=NAVY, limit=3):
        lines = simpleSplit(t, font, size, w)
        if len(lines) > limit:
            raise ValueError(("caption overflow", t, len(lines)))
        for line in lines:
            self.text(x, y, line, size, font, fill)
            y += leading
        return y

    def box(self, x, y, w, h, fill, r=0, stroke=None, sw=1):
        c = self.c
        c.setLineWidth(sw)
        if stroke:
            c.setStrokeColor(colour(stroke))
        if fill:
            c.setFillColor(colour(fill))
        c.roundRect(x, H - y - h, w, h, r, stroke=int(bool(stroke)), fill=int(bool(fill)))

    def line(self, x, y, X, Y, fill=LINE, sw=0.7):
        self.c.setLineWidth(sw)
        self.c.setStrokeColor(colour(fill))
        self.c.line(x, H - y, X, H - Y)

    def picture(self, img, x, y, w, h):
        im = img if isinstance(img, ImageReader) else ImageReader(img)
        self.c.drawImage(im, x, H - y - h, w, h, mask="auto", preserveAspectRatio=True, anchor="c")

    def outline(self, key, title, level=0):
        self.c.bookmarkPage(key)
        self.c.addOutlineEntry(title, key, level, closed=True)

    def page(self, key, title, section=None):
        self.pg += 1
        self.c.bookmarkPage(key)
        self.text(34, 24, "TALON", 12, HEAVY)
        self.line(90, 23, 90, 35, LINE, 1)
        self.text(103, 25, "ASSEMBLY", 10.2, BOLD, TEAL)
        if section is not None:
            for j, (code, label) in enumerate(CHAPTERS.items()):
                hot = code == section
                xp = 225 + 124 * j
                self.box(xp, 26, 7, 7, TEAL if hot else "#d4dfe2", 1)
                self.text(xp + 13, 25, label, 10.3, BOLD if hot else MID, TEAL if hot else GREY)
                self.c.linkRect("", code, (xp, H - 41, xp + 119, H - 19), relative=0, thickness=0)
        else:
            self.text(225, 25, title.upper(), 10.3, BOLD, GREY)
        self.text(W - 34, 24, f"{self.pg:02d}", 11, BOLD, GREY, "right")
        self.line(34, 46, W - 34, 46)
        self.c.linkRect("", "index", (33, H - 42, 175, H - 15), relative=0, thickness=0)

    def arrow(self, a, b, weight=1):
        d = b - a
        length = np.linalg.norm(d)
        if length < 4:
            return
        v = d / length
        n = np.array([-v[1], v[0]])
        f = min(1.0, length / 20) * weight
        h = min(length * 0.56, 12 * f)
        w = 2.65 * f
        tip = 6.45 * f
        points = [
            a - n * w,
            b - v * h - n * w,
            b - v * h - n * tip,
            b,
            b - v * h + n * tip,
            b - v * h + n * w,
            a + n * w,
        ]
        c = self.c
        c.saveState()
        p = c.beginPath()
        p.moveTo(points[0][0], H - points[0][1])
        for x, y in points[1:]:
            p.lineTo(x, H - y)
        p.close()
        c.setLineJoin(1)
        c.setStrokeColor(colour(PAPER))
        c.setLineWidth(max(1.8, 3.6 * f))
        c.setFillColor(colour(ORANGE))
        c.drawPath(p, fill=1, stroke=1)
        c.drawPath(p, fill=1, stroke=0)
        c.restoreState()

    def diagram(self, d, offset, w, h):
        # Arrow bases start at a moving part's silhouette. Stop at the next
        # surface so screw paths never obscure their own heads and washers.
        fixed = {i: (0, 0, 0) for i in d["fixed"]}
        moved = {i: g["by"] for g in d["moves"] for i in g["ids"]}
        parts = {**fixed, **moved}
        img, centres, R, ids, keys = draw_scene(parts, d["view"], moved, w, h, density=self.density)
        self.picture(img, *offset, w, h)
        many = sum(len(g["arrows"]) for g in d["moves"])
        weight = 0.85 if many > 3 else 1.12
        for group in d["moves"]:
            for k in group["arrows"]:
                delta = -R @ group["by"]
                L = np.linalg.norm(delta)
                assert L > 0
                direction = delta / L
                origin = centres[group["target"]] - delta if "target" in group else centres[k]
                runs = np.arange(0, L + 0.1, 0.45)
                route = np.round((origin + runs[:, None] * direction) * self.density).astype(int)
                index = ids[
                    np.clip(route[:, 1], 0, ids.shape[0] - 1),
                    np.clip(route[:, 0], 0, ids.shape[1] - 1),
                ]
                hit = np.nonzero(
                    np.isin(index, [keys.index(a) for a in group["ids"]])
                    if group.get("unit")
                    else index == keys.index(k)
                )[0]
                start = runs[hit[-1]] + 3 if len(hit) else 0
                contact = runs[(runs > start + 1) & (index != 0)]
                end = min(L - 1, contact[0] - 2 if len(contact) else L - 1)
                if "bore" in group:
                    # The projected silhouette of the open claw is well
                    # behind its two upper bores. Aim at each actual entry
                    # instead of stopping on an unrelated edge in front.
                    start = max(1.0, start)
                    end = L - (group["bore"] + 11.7) * np.linalg.norm(R[:, 0]) - 6.0
                if end - start < 15:
                    end = min(L * 0.96, max(end, start + 20))
                    start = max(0, min(end - 17, start))
                if end - start > 75:
                    start = end - 62
                a = offset + origin + direction * start
                b = offset + origin + direction * end
                if group.get("reverse"):
                    a, b = b, a
                self.arrow(a, b, weight)
        for group in d["moves"]:
            for pid in set(group["ids"]) & {102, 103, 104}:
                # Leaders touch the screw groups on the visible side only.
                proxy = mesh(pid)
                faces = [
                    m.bounds.mean(0)
                    for m in proxy.split(only_watertight=False)
                    if m.bounds.mean(0)[1] < 0
                ]
                faces = np.array(faces)
                for left, tag in [
                    (True, "4× M2 × 6"),
                    (False, "2× M3 × 10" if pid == 104 else "1× M3 × 10"),
                ]:
                    select = faces[(faces[:, 0] < faces[:, 0].min() + 16) == left]
                    assert len(select) == (4 if left else (2 if pid == 104 else 1))
                    all_pts = proxy.vertices @ R.T
                    pts = centres[pid] + select @ R.T - (all_pts.min(0) + all_pts.max(0)) / 2
                    x, y = offset + np.array([pts[:, 0].mean(), pts[:, 1].max()])
                    bx = np.clip(
                        x + ((-42 if left else 42) if pid == 104 else 0),
                        offset[0] + 49,
                        offset[0] + w - 49,
                    )
                    by = offset[1] + h - 33
                    if y + 30 > by:
                        # Move labels to top when the wrist fills the panel.
                        by = offset[1] + 1
                        y = offset[1] + pts[:, 1].min()
                        a, b = y - 6, by + 24
                    else:
                        a, b = y + 6, by
                    self.line(x, a, bx, b, PAPER, 3.6)
                    self.line(x, a, bx, b, TEAL, 1.25)
                    self.box(bx - 45, by, 90, 24, TEAL, 6)
                    self.text(bx, by + 6, tag, 12, BOLD, PAPER, "centre")
        return set(parts)

    def tray(self, d):
        x, w = 558, 200
        self.box(x, 64, w, 289, TINT, 11)
        self.text(x + 15, 79, "YOU NEED" if d["tray"] else "CHECK", 10.8, HEAVY, TEAL)
        step = 48
        if not d["tray"]:
            self.para(x + 15, 118, 167, d["note"], 14.3, 20, MID, NAVY, 8)
            return
        for j, (k, num, label) in enumerate(d["tray"]):
            y = 104 + j * step
            if j:
                self.line(x + 13, y - 4, x + w - 13, y - 4, "#d1e3e2")
            self.picture(icon(k, label), x + 12, y + 2, 49, 34)
            self.text(x + 72, y + 2, f"{num}×", 14, BOLD, TEAL)
            self.text(x + 72, y + 20, label, 11.8, MID, width=w - 84)
            if isinstance(k, str) and not k.startswith("reuse_"):
                self.hardware[k] += num

        if d["tray"][0][0] in (51, 54):
            # The counterbores face down. Slots open through the long rib of the
            # far edge on the L print and of the near edge on the R print.
            self.line(x + 13, 249, x + w - 13, 249, "#d1e3e2")
            self.text(x + 15, 260, "SORT THE PAIR", 10.5, HEAVY, TEAL)
            self.para(
                x + 15,
                278,
                169,
                "Lay the keys up with the round ends on your left. Slots on the far edge mean L. Slots on the near edge mean R.",
                11.4,
                14.8,
                MID,
                NAVY,
                4,
            )

    def step(self, code, num, d):
        label = CHAPTERS[code]
        key = f"s{num}"
        self.page(key, label, code)
        if d is STEPS[code][0]:
            self.outline(code, label)
        self.outline(key, f"{num:02d}   {d['title']}", 1)
        self.box(34, 64, 58, 58, TEAL, 11)
        self.text(63, 78, f"{num:02d}", 28, HEAVY, PAPER, "centre")
        self.text(108, 65, d["title"], 23.6, HEAVY, NAVY, width=430)
        self.para(109, 95, 427, d["text"], 13.2, 16.7, REG, NAVY, 3)
        self.tray(d)
        parts = self.diagram(d, np.array([32, 155]), 505, 353)
        self.shown.update(parts)
        sub = d["inset"]
        self.box(558, 366, 200, 208, PAPER, 11, LINE, 1)
        self.text(573, 381, "DETAIL", 10.4, HEAVY, TEAL)
        static = {k: (0, 0, 0) for k in sub["ids"]}
        active = set(k for g in d["moves"] for k in g["ids"])
        image = draw_scene(
            static, sub["view"], active, 178, 121, mode="small", density=self.density
        )[0]
        self.picture(image, 569, 403, 178, 121)
        self.para(572, 536, 174, sub["label"], 11.3, 13, MID, GREY, 2)
        self.line(34, 524, 538, 524)
        self.text(34, 544, "CHECK" if d["tray"] else "NEXT", 10.6, HEAVY, TEAL)
        note = (
            d["note"]
            if d["tray"]
            else (
                "Support the empty mount while checking it."
                if num == 12
                else "Refit the clamp and repeat the stability check before adding the motors."
            )
        )
        self.para(94, 542, 439, note, 12.2, 15.8, MID, NAVY, 2)
        self.c.showPage()

    def finish(self):
        self.c.save()


BOM = Counter(
    {
        "M2x6": 36,
        "M3x10": 18,
        "M3x25": 12,
        "nut": 8,
        "washer": 10,
        "case": 20,
        "drive": 6,
        "passive": 3,
        "retainer": 9,
    }
)


def verify_data():
    identity = [(o["name"], o["body"]) for o in DB]
    if (
        hashlib.sha256(json.dumps(identity).encode()).hexdigest()
        != "742b82a7644e41c0b6f869e91b1d21b5ee7dcbcab262dc58b0efe3c5e3784375"
    ):
        raise ValueError("Assembly mesh indices changed. Remap the book before building it.")
    assert list(STEPS) == list(CHAPTERS) and [len(g) for g in STEPS.values()] == [13, 10, 10, 11]
    hardware = Counter()
    all_ids = set()
    for d in sum(STEPS.values(), []):
        ids = d["fixed"] + [i for m in d["moves"] for i in m["ids"]]
        assert len(set(ids)) == len(ids) and set(d["inset"]["ids"]) <= set(range(141))
        all_ids.update(ids)
        for m in d["moves"]:
            assert set(m["arrows"]) <= set(m["ids"])
        for k, q, _ in d["tray"]:
            if isinstance(k, str) and not k.startswith("reuse_"):
                hardware[k] += q
    assert all_ids == set(range(141)) and hardware == BOM
    return hardware


def report():
    return json.loads((ROOT / "sim/packed.json").read_text())


def duration(seconds):
    h, m = divmod((seconds + 30) // 60, 60)
    return f"{h} h {m:02d} min" if h else f"{m} min"


def seconds(row):
    return sum(
        int(n) * {"h": 3600, "m": 60, "s": 1}[t]
        for n, t in re.findall(r"(\d+)([hms])", row["time"])
    )


class Manual(Book):
    def link(self, x, y, w, h, key):
        self.c.linkRect("", key, (x, H - y - h, x + w, H - y), relative=0, thickness=0)

    def head(self, key, group, title, lead):
        self.page(key, group)
        self.outline(key, title)
        self.text(34, 63, title, 27, HEAVY, width=724)
        self.para(35, 102, 722, lead, 13.3, 17, REG, GREY, 2)

    def foot(self, label, copy, hot=False):
        self.box(34, 531, 724, 49, "#fff0e6" if hot else TINT, 8)
        self.text(48, 548, label, 10.6, HEAVY, "#993915" if hot else TEAL, width=97)
        self.para(151, 541, 596, copy, 12.2, 15.4, MID, NAVY, 2)

    def scene(self, indices, view, x, y, w, h, pose=None):
        im = draw_scene(
            {k: (0, 0, 0) for k in indices},
            view,
            {},
            w,
            h,
            mode="cover",
            density=self.density,
            transforms=frames(pose) if pose is not None else None,
        )[0]
        self.picture(im, x, y, w, h)

    def cover(self):
        self.pg += 1
        self.outline("cover", "Talon")
        self.box(0, 0, W, H, "#f0f6f5")
        self.box(0, 0, 12, H, TEAL)
        # A single continuous shape behind the folded arm, framing the actual CAD.
        self.c.setFillColor(colour("#d8eae7"))
        self.c.circle(569, 316, 222, stroke=0, fill=1)
        self.scene(range(141), [0.38, -1, 0.42], 323, 27, 449, 551, EXAMPLE)
        self.box(45, 47, 21, 21, TEAL, 5)
        self.box(51, 53, 9, 9, "#f0f6f5", 2)
        self.text(77, 51, "DESKARM    /    BUILD SERIES", 11.7, BOLD, TEAL)
        self.text(41, 154, "TALON", 71, HEAVY, NAVY, width=284)
        self.text(46, 239, "Illustrated assembly", 22.2, BOLD, NAVY)
        self.para(
            47,
            279,
            250,
            "A desk-mounted robot arm with a direct-drive pivot claw.",
            15,
            20,
            REG,
            GREY,
            3,
        )
        self.line(47, 370, 288, 370, "#b2ceca", 1)
        for i, (k, v) in enumerate(
            [("44", "assembly steps"), ("07", "single-material plates"), ("06", "Hiwonder servos")]
        ):
            self.text(47, 390 + i * 31, k, 17, HEAVY, TEAL)
            self.text(87, 393 + i * 31, v, 13.3, MID, NAVY)
        self.text(47, 540, "ANYCUBIC KOBRA X    /    0.4 mm", 11.3, BOLD, TEAL)
        self.link(20, 18, 745, 575, "index")
        self.c.showPage()

    def contents(self):
        self.head(
            "index",
            "Contents",
            "Build in four stages",
            "Select a chapter or use the PDF bookmarks. Tap TALON at the top of any page to return here.",
        )
        groups = [
            ("edge", 1, 13, [0, *range(4, 35), 140], [1, -1, 0.56]),
            (
                "tower",
                14,
                23,
                [0, 1, 2, 3, 39, 47, *range(62, 76), *range(105, 116)],
                [-0.74, -1, 0.65],
            ),
            (
                "links",
                24,
                33,
                [39, *range(47, 56), *range(68, 92), 102, 103, *range(115, 118)],
                [0.74, -1, 0.42],
            ),
            (
                "hand",
                34,
                44,
                [
                    *range(56, 62),
                    *range(92, 102),
                    104,
                    118,
                    119,
                    120,
                    122,
                    124,
                    126,
                    *range(128, 140),
                ],
                [-0.6, -1, 1.3],
            ),
        ]
        for j, (k, start, end, ids, v) in enumerate(groups):
            x = 34 + j * 184
            self.box(x, 139, 172, 175, LIGHT, 8)
            self.scene(ids, v, x + 7, 149, 158, 98, EXAMPLE if k == "links" else None)
            self.text(x + 12, 260, f"STEPS  {start:02} – {end:02}", 10.2, HEAVY, TEAL)
            self.text(x + 12, 281, CHAPTERS[k], 14.8, BOLD, width=146)
            self.link(x, 138, 172, 178, k)
        blocks = [
            ("03", "Hardware and tools", "hardware"),
            ("04", "Tune each spool", "spools"),
            ("05", "Print the seven plates", "print1"),
            ("07", "Check the real hardware", "gauges"),
            ("08", "Find a printed part", "parts1"),
            ("10", "Identify the servos", "motors"),
            ("55", "Route the leads", "leads"),
            ("56", "Final checks", "ready"),
        ]
        for j, (p, label, target) in enumerate(blocks):
            y = 339 + (j % 4) * 34
            x = 35 + (j // 4) * 370
            self.line(x, y + 24, x + 350, y + 24)
            self.text(x, y, p, 12.6, BOLD, TEAL)
            self.text(x + 38, y, label, 13, MID)
            self.text(x + 345, y, "›", 16, BOLD, TEAL, "right")
            self.link(x, y - 6, 354, 30, target)
        for j, (t, col) in enumerate(
            [
                ("Already fitted", "#abbac5"),
                ("Add this part", "#1c9e96"),
                ("Fasteners", GOLD),
                ("Soft parts", "#53bc9e"),
            ]
        ):
            x = 35 + 150 * j
            self.box(x, 494, 12, 12, col, 3)
            self.text(x + 19, 494, t, 11.2, MID, GREY)
        self.arrow(np.array([644, 500]), np.array([676, 500]), 0.91)
        self.text(684, 494, "Direction", 11.2, MID, GREY)
        self.foot(
            "BEFORE STEP 1",
            "Measure the desk first. Use a solid, reinforced edge 12–32 mm thick. Stop if the core is unknown, hollow or damaged. Print the fit checks before starting the long plates.",
            True,
        )
        self.c.showPage()

    def hardware_page(self):
        self.head(
            "hardware",
            "Preparation",
            "Sort the hardware",
            "Allow five servo leads and one controller lead. Measure for the 210 mm and 258 mm spans plus slack before step 16. Counts below include the optional pod. Check sizes with calipers.",
        )
        for x, t in [(35, "SCREWS, NUTS & WASHERS"), (408, "SERVO HARDWARE")]:
            self.text(x, 145, t, 11.2, HEAVY, TEAL)
            self.line(x, 164, x + 348, 164)
        left = [
            ("M2x6", "M2 × 6 low head", "Head up to 3.8 mm wide × 1.4 mm high."),
            ("M3x10", "M3 × 10 button", "Unflanged. Use a 2 mm hex key."),
            ("M3x25", "M3 × 25 button", "Fully threaded. Only 10 without the pod."),
            ("nut", "Plain M3 hex nut", "5.5 mm across flats × 2.4 mm high."),
            ("washer", "M3 flat washer", "3.2 mm bore × 7 mm across × 0.5 mm."),
        ]
        right = [
            ("drive", "Metal drive disc", "One per motor. Check spline and depth."),
            ("passive", "Passive disc + support", "One each for J2, J3 and J4."),
            ("retainer", "Centre retainer", "Match each drive and passive disc."),
            ("case", "Case mounting screw", "Use the correct thread and length."),
            (40, "BusLinker V3.0", "Check the board and plugs against 31."),
        ]
        for col, rows in enumerate((left, right)):
            x = 35 + 373 * col
            for i, (k, label, tip) in enumerate(rows):
                y = 174 + i * 53
                self.picture(icon(k), x + 1, y + 2, 53, 35)
                self.text(x + 67, y + 1, f"{BOM[k] if k != 40 else 1}×", 13.6, HEAVY, TEAL)
                self.text(x + 106, y + 1, label, 13, BOLD, width=237)
                self.text(x + 67, y + 22, tip, 11.4, REG, GREY, width=281)
                self.line(x, y + 43, x + 348, y + 43)
        self.para(
            35,
            450,
            346,
            "Measure below the head. Use M3 × 0.5 threads and heads up to 5.7 mm wide × 1.65 mm high. Keep the factory case screws in place.",
            12.3,
            16.2,
            REG,
            NAVY,
            4,
        )
        self.para(
            408,
            450,
            348,
            "For M2, use a driver at least 70 mm long with a shaft up to 4 mm across. For M3, allow 80 mm of reach and a handle no wider than 24 mm.",
            12.3,
            16.2,
            REG,
            NAVY,
            4,
        )
        self.foot(
            "TEST FIRST",
            "Try the loose discs with gauge 00a. The M2 screws should enter about 2.45–2.50 mm. Check they hold securely without bottoming or rubbing the motor.",
        )
        self.c.showPage()

    def calibration(self, stats):
        self.head(
            "spools",
            "Print setup",
            "Check each spool for stringing",
            "Open the matching 3MF in Calibration as a project. Test black and white PLA separately. Each test uses less than 1 g.",
        )
        # Small side elevations of the two-post test. The middle panel shows a failed string.
        for j, (title, bad) in enumerate([("Clean gap", False), ("Fine strands", True)]):
            x = 35 + 177 * j
            self.box(x, 138, 165, 124, LIGHT, 8)
            for a in [x + 28, x + 112]:
                self.box(a, 211, 26, 8, NAVY, 2)
                self.box(a + 6, 162, 14, 51, TEAL, 3)
            self.line(x + 17, 220, x + 149, 220, GREY, 1.2)
            if bad:
                for k in range(4):
                    self.c.setLineWidth(0.8)
                    self.c.setStrokeColor(colour(ORANGE))
                    y = 167 + k * 9
                    self.c.bezier(
                        x + 48,
                        H - y,
                        x + 73,
                        H - y - 9,
                        x + 86,
                        H - y - 6,
                        x + 118,
                        H - y - (6 if k % 2 else -4),
                    )
            self.text(x + 82.5, 233, title, 12.3, BOLD, "#b6421d" if bad else TEAL, "centre")
        self.text(410, 142, "TWO POSTS   /   65 mm APART", 11.4, HEAVY, TEAL)
        self.para(
            410,
            165,
            340,
            "Use dry filament. Feed TPU 95A from the external holder. Check the first layer and the gap between the posts. Look for strands, blobs or a weak restart after each jump.",
            13.3,
            17.9,
            REG,
            NAVY,
            5,
        )
        self.text(35, 286, "PROJECT", 10.2, HEAVY, TEAL)
        for x, t in [
            (197, "TIME"),
            (299, "NOZZLE °C"),
            (435, "BED °C"),
            (531, "PULLBACK"),
            (650, "FIRST / OUTER"),
        ]:
            self.text(x, 286, t, 10.2, HEAVY, TEAL)
        self.line(34, 303, 758, 303)
        for i, (n, m) in enumerate(stats["Calibration"].items()):
            y = 313 + 32 * i
            for x, t in [
                (35, n + ".3mf"),
                (197, duration(seconds(m))),
                (299, f"{m['nozzle_first_c']}  /  {m['nozzle_c']}"),
                (435, str(m["bed_c"])),
                (531, f"{m['transitions']['min_retraction_mm']:g} mm"),
                (650, f"{m['first_mm_s']} / {m['outer_mm_s']} mm/s"),
            ]:
                self.text(x, y, t, 12.2, BOLD if x == 35 else MID, NAVY)
            self.line(34, y + 21, 758, y + 21)
        self.para(
            35,
            414,
            718,
            "Nozzle values show first layer / later layers. The last column gives first-layer and outer-wall speeds. These are project settings for the stock 0.4 mm nozzle. Your spool may need adjustments.",
            12.3,
            16.7,
            REG,
            GREY,
            3,
        )
        self.para(
            35,
            463,
            719,
            "If you see webs, dry the spool as directed by its maker and clean the nozzle safely. Retest. If the layers bond well, try 5 °C cooler on later layers within the spool range. Change one setting at a time. Use the slicer’s retraction test if strings persist.",
            12.2,
            16.3,
            REG,
            NAVY,
            4,
        )
        self.foot(
            "KEEP A NOTE",
            "Save the cleanest repeatable result for that spool and apply it to the matching projects. Stop if the feed skips, the restart is thin or the layers split. Check the preview after any setting change.",
        )
        self.c.showPage()

    def bed(self, x, y, size, name, items):
        """Project the same print-oriented STLs at the coordinates of this 3MF."""
        from cad.verify import solid

        c = self.c
        self.box(x, y, size, size, "#e4edef", 4, LINE, 0.65)
        mm = size / 260
        for t in range(26, 260, 26):
            self.line(x + t * mm, y, x + t * mm, y + size, "#cedde1", 0.32)
            self.line(x, y + t * mm, x + size, y + t * mm, "#cedde1", 0.32)
        ink = "#168c7a" if "tpu" in name else "#396781" if "petg" in name else "#344858"
        if "white" in name:
            ink = PAPER
        for part, X, Y in items:
            body = solid("print/stl/" + part + ".stl")
            plan = body.project()
            left, bottom, right, top = plan.bounds()
            p = c.beginPath()
            for loop in plan.to_polygons():
                coords = (
                    np.array(loop)
                    - np.array([(left + right) / 2, (top + bottom) / 2])
                    + np.array([X, Y])
                )
                for k, (a, b) in enumerate(coords):
                    fn = p.moveTo if k == 0 else p.lineTo
                    fn(x + a * mm, H - y - size + b * mm)
                p.close()
            c.setLineWidth(0.48 if ink == PAPER else 0.24)
            c.setStrokeColor(colour(NAVY))
            c.setFillColor(colour(ink))
            c.drawPath(p, stroke=1, fill=1, fillMode=0)

    def plate_plan(self, stats, items, main=False):
        n = 2 if main else 1
        self.head(
            "print" + str(n),
            f"Print queue    /    {n} of 2",
            "Print the links, frame and claw" if main else "Start with the fit checks",
            "Print these after the tests pass. Keep the original orientation, spacing, object settings and painted supports."
            if main
            else "Open Packed files as projects at 100% in Anycubic Slicer Next. Print by layer. Check the preview.",
        )
        notes = [
            ("Six fit gauges", "Black PLA", "Try the gauges on page 7. Keep both bumps on 00g."),
            (
                "Soft parts",
                "TPU 95A",
                "Try one of the two tips on 00g. Check both liners and four ties.",
            ),
            (
                "Small clamp parts",
                "Black PETG",
                "Try the pad, riser and two wheels with hardware in steps 1–4.",
            ),
            (
                "Saddle",
                "Black PETG",
                "Print only after the trial fits. Check the four nut pockets.",
            ),
            (
                "Both link pairs",
                "White PLA",
                "Cool flat. Pair one left and one right of each length. Keep the cube.",
            ),
            (
                "Frame and pod",
                "Black PLA",
                "Sort the three crowns from the two sockets. Set 30 and 31 aside.",
            ),
            (
                "Deck and hand",
                "Black PLA",
                "Remove support from 36 and 37. Check all four pilot holes in 12.",
            ),
            (
                "Six-plate option",
                "Black PETG",
                "From Combine-PETG, use this instead of BOTH 02 and 03 only after a proven fit.",
            ),
        ]
        plans = list(stats["Packed"].items()) + list(stats["Combine-PETG"].items())
        for j in range(4):
            idx = j + 4 * main
            name, m = plans[idx]
            title, material, note = notes[idx]
            x = 34 + 369 * (j % 2)
            y = 143 + (j // 2) * 187
            self.box(x, y, 355, 173, LIGHT if idx != 7 else "#fff3ea", 9)
            self.bed(x + 11, y + 33, 129, name, items[name])
            self.text(x + 12, y + 11, name + ".3mf", 11.5, BOLD, TEAL if idx != 7 else "#9a3c15")
            self.text(
                x + 340,
                y + 11,
                f"{m['objects']} pieces" if m["objects"] != 1 else "1 piece",
                10.5,
                MID,
                GREY,
                "right",
            )
            self.text(x + 154, y + 36, title, 15.4, HEAVY, width=191)
            self.text(x + 154, y + 61, material, 11.7, BOLD, TEAL)
            self.text(
                x + 154,
                y + 79,
                f"{m['grams']:.1f} g    /    {duration(seconds(m))}",
                11.9,
                MID,
                GREY,
            )
            self.para(x + 154, y + 104, 187, note, 11.2, 14.0, REG, NAVY, 4)
            if idx in [0, 1, 2]:
                self.link(x, y, 355, 173, "s1" if idx == 2 else "gauges")
        if main:
            total = stats["packed"]
            self.foot(
                "FULL SET",
                f"{total['objects']} pieces on seven plates. Allow about {duration(total['seconds'])} and {total['grams']:.0f} g, plus spool tests and changeovers. The extra PETG project repeats five pieces. Choose one route.",
            )
        else:
            self.foot(
                "USE THESE IDS",
                "The first two digits in a filename identify the plate. The numbers in the parts trays refer to individual pieces. Use the matching pictures on pages 8 and 9 to sort them.",
            )
        self.c.showPage()

    def gauges(self):
        self.head(
            "gauges",
            "Preparation",
            "Try all six gauges",
            "If any fit needs force, stop. Check the scale, first layer and actual hardware before the long prints.",
        )
        rows = [
            (
                "00a",
                "Metal discs",
                "Test the four holes on the 14 mm circle and the 7.7 mm centre. Try both drive and passive fittings on their actual shafts.",
            ),
            (
                "00b",
                "Back of J5 and J6",
                "Check both HX-35H rear mounting patterns at 20.5 × 24.5 mm. Check the plugs, raised panel and unused rear boss.",
            ),
            (
                "00c",
                "Motor spacing",
                "One notch checks 40.50 mm across HM discs. Two check 35.50 mm from the H rear mounting face to its drive disc. Verify with calipers.",
            ),
            (
                "00d",
                "Plug opening",
                "Feed the lead ends one at a time through the 10.5 × 15 mm opening. Check the latch and bend. Hold the plug housing.",
            ),
            (
                "00f",
                "Desktop and M3 kit",
                "Check 68 mm above and 42 mm beneath the edge. Try the nut in the hex, the head in the small circle and the washer in the larger one.",
            ),
            (
                "00g",
                "Tip retention",
                "Remove the support around both bumps. Slide on tip 38 from plate 01. Stop if it tears, slips or takes excessive force.",
            ),
        ]
        for j, (k, t, copy) in enumerate(rows):
            x = 35 + 370 * (j % 2)
            y = 144 + 126 * (j // 2)
            self.line(x, y, x + 351, y)
            self.picture(icon(141 + j), x + 1, y + 23, 80, 64)
            self.text(x + 94, y + 14, k, 13.6, HEAVY, TEAL)
            self.text(x + 135, y + 14, t, 13.2, BOLD, width=213)
            self.para(x + 94, y + 37, 255, copy, 11.8, 15.5, REG, NAVY, 5)
        self.foot(
            "TEST HOLES",
            "The four holes on 00c get larger in this order. For M2, try the 1.72 mm pilot and 2.45 mm clearance. For M3, try 2.62 and 3.45 mm. Start screws by hand on this scrap first.",
        )
        self.c.showPage()

    def inventory(self, stats, hand=False):
        # A visual index of the 26 remaining distinct printed parts.
        n = 2 if hand else 1
        self.head(
            "parts" + str(n),
            f"Parts key    /    {n} of 2",
            "Links, wrist and claw" if hand else "Desk mount, base and pod",
            "Match the mirrored pairs by length. Part 06 measures 191 mm. Part 07 measures 239 mm."
            if hand
            else "Sort the prints by shape. Match each large number to the parts tray. The six gauges are on page 7.",
        )
        rows = [
            ("01", "Base deck", 0),
            ("02", "Keeper ring", 1),
            ("03", "Servo strap", 2),
            ("04", "Shoulder tower", 39),
            ("30", "Pod lid", 37),
            ("31", "Board tray", 38),
            ("32", "Desk saddle", 4),
            ("33", "Pressure pad", 5),
            ("34", "Riser", 6),
            ("35", "Thumbwheel", 15),
            ("39", "Upper liner", 7),
            ("40", "Lower liner", 8),
            ("06", "Upper · L and R", 51),
            ("07", "Forearm · L and R", 54),
            ("08", "Wrist side", 56),
            ("09", "Motor socket", 50),
            ("11", "Yoke", 58),
            ("12", "Roll cup", 59),
            ("25", "Crown", 47),
            ("23", "Trim ring", 61),
            ("29", "Wire band", 60),
            ("36", "Fixed claw", 128),
            ("37", "Moving hook", 129),
            ("38", "Fingertip", 130),
            ("41", "Cable tie", 147),
            ("20", "Practice cube", 148),
        ]
        source = {}
        for name, m in stats["Packed"].items():
            for part, count in m["layers_per_object"].items():
                code = part.split("_")[0]
                plate, n, spool = source.get(code, (name[:2], 0, m["material"]))
                assert (name[:2], m["material"]) == (plate, spool)
                source[code] = (plate, n + len(count), spool)
        assert source["06"] == source["07"] == ("04", 2, "PLA")
        assert len(source) == 32 and set(source) == {p for p, _, _ in rows} | {
            "00a",
            "00b",
            "00c",
            "00d",
            "00f",
            "00g",
        }
        show = rows[12:] if hand else rows[:12]
        col = len(show) // 2
        for j, (code, t, k) in enumerate(show):
            x = 35 + 369 * (j // col)
            h = 383 / col
            y = 138 + (j % col) * h
            plate, q, spool = source[code]
            self.line(x, y, x + 352, y)
            if code in ("06", "07"):
                self.scene([k], [0.27, -1, 0.89], x + 3, y + 4, 92, h - 8)
            else:
                self.picture(icon(k), x + 5, y + 7, 83, h - 14)
            self.text(x + 102, y + h * 0.5 - 11.5, code, 18, HEAVY, TEAL)
            self.text(x + 144, y + h * 0.5 - 17, t, 13.7, BOLD, NAVY, width=160)
            self.text(x + 144, y + h * 0.5 + 4, f"Plate {plate}   /   {spool}", 11.1, REG, GREY)
            self.text(x + 344, y + h * 0.5 - 8, str(q) + "×", 14.5, HEAVY, NAVY, "right")
            self.link(x, y, 352, h, "print1" if int(plate) < 4 else "print2")
        self.foot(
            "INSPECT",
            "Check the screw seats on 06, 07, 08 and 37. They need clear centres and flat seating. Clear the driver channel in 36. Reject twisted links, layer splits and loose tips."
            if hand
            else "Try a nut in all four pockets on 32. Check for stray strands in the slots of 03. Look for six level pads inside 01. Check the pod with all plugs fitted before closing it.",
        )
        self.c.showPage()

    def motors(self):
        self.head(
            "motors",
            "Preparation",
            "Label the six servos",
            "Use the matching Hiwonder procedure to identify and centre one loose motor at a time. Mark its neutral position.",
        )
        # Label the real projected shafts in a folded view.
        im, centres, _, _, _ = draw_scene(
            {i: (0, 0, 0) for i in range(141)},
            [0.45, -1, 0.34],
            {},
            340,
            365,
            mode="cover",
            density=self.density,
            transforms=frames(REACHING),
        )
        self.picture(im, 35, 139, 340, 365)
        anchors = [
            (67, 16, 30),
            (73, 26, -28),
            (81, 17, 34),
            (89, -21, 32),
            (96, -3, -31),
            (101, 16, 36),
        ]
        for j, (key, dx, dy) in enumerate(anchors):
            p = centres[key] + [35, 139]
            x, y = p + [dx, dy]
            self.line(*p, x, y, PAPER, 3.6)
            self.line(*p, x, y, TEAL, 1.35)
            self.box(x - 14, y - 11, 28, 22, TEAL, 6, PAPER, 1.1)
            self.text(x, y - 5.4, "J" + str(j + 1), 11.5, BOLD, PAPER, "centre")
        self.text(401, 146, "JOINT", 10.8, HEAVY, TEAL)
        self.text(536, 146, "MODEL", 10.8, HEAVY, TEAL)
        self.text(646, 146, "YOUR BUS ID", 10.8, HEAVY, TEAL)
        for j, t in enumerate(
            ["Base yaw", "Shoulder", "Elbow", "Wrist pitch", "Wrist roll", "Claw pivot"]
        ):
            y = 175 + j * 33
            self.text(401, y, "J" + str(j + 1), 12.5, BOLD, TEAL)
            self.text(429, y, t, 12.7, MID, NAVY)
            self.text(536, y, "HX-35HM" if j < 4 else "HX-35H", 12.7, BOLD)
            self.c.acroForm.textfield(
                name=f"bus_id_J{j + 1}",
                tooltip=f"Bus ID for J{j + 1}, {t}",
                maxlen=3,
                x=647,
                y=H - y - 11,
                width=95,
                height=18,
                borderWidth=0,
                fontSize=12,
                fillColor=colour(PAPER),
                textColor=colour(NAVY),
                fontName="Helvetica",
            )
            self.line(647, y + 11, 742, y + 11, GREY, 0.6)
        self.para(
            401,
            384,
            345,
            "Record a unique ID for each motor. H and HM use different scales. Mark the centres. Check each loose plug before the side plates cover the ports.",
            12.8,
            16.5,
            REG,
            NAVY,
            4,
        )
        self.para(
            401,
            453,
            345,
            "Unplug power before changing leads. Leave the rear disc off J1, J5 and J6. Use both sides on J2, J3 and J4.",
            12.8,
            16.5,
            REG,
            NAVY,
            4,
        )
        self.foot(
            "POWER OFF",
            "Put the joints together with power disconnected. Support the arm throughout. Use the 12 V, 5 A adapter for one unloaded servo at a time.",
            True,
        )
        self.c.showPage()

    def leads(self):
        self.head(
            "leads",
            "Finishing",
            "Route the leads",
            "Keep power disconnected. Support the joints. Leave a relaxed loop at each pivot, including the offset roll joint.",
        )
        self.box(34, 138, 724, 183, LIGHT, 10)
        indices = [*range(47, 56), *range(68, 92), 102, 103, 115, 116, 117]
        image, centres, R, _, _ = draw_scene(
            {i: (0, 0, 0) for i in indices},
            [0.055, -0.42, 1],
            {},
            686,
            134,
            mode="cover",
            density=self.density,
        )
        self.picture(image, 53, 178, 686, 134)
        self.text(49, 150, "PORT SIDE    /    TWO TIES PER LINK", 10.4, HEAVY, TEAL)
        # Routing order shows lead lengths only. No power distribution implied.
        self.line(390, 155, 724, 155, GREY, 1.1)
        for j, name in enumerate(["Board", "J1", "J2", "J3", "J4", "J5", "J6"]):
            xp = 392 + 54 * j
            w = 48 if j == 0 else 31
            self.box(xp - w / 2, 145, w, 20, TEAL, 5)
            self.text(xp, 150, name, 10.5, BOLD, PAPER, "centre")
        for pid, start, length in [(51, 0, 210), (54, 210, 258)]:
            shape = mesh(pid)
            uv = shape.vertices @ R.T
            base = centres[pid] + [53, 178] - (uv.min(0) + uv.max(0)) / 2
            for u, y in cable_slots(length):
                # Centre of each 6.8 × 2.7 slot on the upper return.
                p = base + R @ np.array([start + u, y, 147.5])
                self.arrow(p - [0, 34], p - [0, 1])
        self.box(34, 335, 219, 181, TINT, 9)
        self.text(49, 352, "OPTIONAL   /   PART 41", 10.6, HEAVY, TEAL)
        self.scene([147], [0, -0.55, 1], 47, 380, 192, 45)
        self.text(49, 442, "4×", 18, HEAVY, TEAL)
        self.para(
            89,
            441,
            148,
            "Soft TPU ties from plate 01. Use them for leads only.",
            12.2,
            16.7,
            MID,
            NAVY,
            4,
        )
        notes = [
            (
                "1",
                "Feed the thin end of a tie through a slot. Wrap the lead loosely and draw the tail through the eye. Repeat at the other three arrows.",
            ),
            (
                "2",
                "Leave a loose loop outside J3. Keep wires and tie heads out of the gap between 06 and 07. Route the base lead behind the clamp.",
            ),
            (
                "3",
                "Support the arm with power off. Fold slowly by hand. Stop if the sides rub, a lead pulls tight or a plug shifts. Never force the joint.",
            ),
        ]
        for j, (num, t) in enumerate(notes):
            y = 340 + j * 61
            self.box(273, y, 24, 24, TEAL, 6)
            self.text(285, y + 5, num, 13.2, BOLD, PAPER, "centre")
            self.para(309, y + 1, 446, t, 12.4, 15.6, REG, NAVY, 3)
        self.foot(
            "CHECK SLACK",
            "Allow for the full 210 mm and 258 mm spans and a loop at each end. Measure the leads on the arm. Verify the pinout, conductor size and current rating before adding extensions.",
        )
        self.c.showPage()

    def signoff(self):
        self.head(
            "ready",
            "Finishing",
            "Check the complete arm",
            "Support the unplugged arm. Revisit the linked steps if anything moves unexpectedly.",
        )
        self.scene(range(141), [-0.62, -1, 0.42], 28, 135, 295, 362, REACHING)
        rows = [
            (
                "Desk mount",
                "Both liners sit flat. The top stays unmarked. There is no rocking, sliding or flex. Recheck after a day and after every removal.",
                "s11",
            ),
            (
                "Base and links",
                "All screw heads sit flat. Both plates are fitted at every joint. No cracks, lifted layers, binding or cables in the joint gaps.",
                "s20",
            ),
            (
                "Wrist and claw",
                "All four long screws are seated. Both soft tips stay on and face inward. Check every plug, joint label and centre mark.",
                "s38",
            ),
            (
                "Before powered tests",
                "Confirm the supply, polarity, wiring, current limits, protection and accessible cutoff for the complete arm. Check each motor ID and its limits.",
                "motors",
            ),
            (
                "First movement",
                "After those checks, clear the area. Begin unloaded with low speed and limited force under supervision. Keep hands and electronics out of reach.",
                "leads",
            ),
        ]
        for j, (t, copy, k) in enumerate(rows):
            x = 337
            y = 133 + 79 * j
            self.line(x, y, x + 418, y)
            self.c.acroForm.checkbox(
                name=f"final_check_{j + 1}",
                tooltip=t,
                x=x + 1,
                y=H - y - 23,
                size=13,
                checked=False,
                buttonStyle="check",
                borderWidth=1,
                fillColor=colour(PAPER),
                borderColor=colour(TEAL),
                textColor=colour(TEAL),
            )
            self.text(x + 26, y + 9, t, 13.3, BOLD, TEAL)
            self.para(x + 26, y + 29, 389, copy, 11.8, 14.8, REG, NAVY, 3)
            self.link(x + 23, y + 4, 379, 24, k)
        self.foot(
            "PROTOTYPE",
            "No measured load rating. A 12 V, 5 A adapter and a BusLinker do not establish a safe six-servo power path. Verify it separately. Try a weighed practice cube before real desk objects.",
            True,
        )
        self.c.showPage()


def build(path=OUTPUT, density=3):
    from scripts.packed_projects import plans, verify_report

    verify_data()
    stats = report()
    verify_report(stats)
    items, _ = plans()
    path.parent.mkdir(parents=True, exist_ok=True)
    b = Manual(path, density)
    b.cover()
    b.contents()
    b.hardware_page()
    b.calibration(stats)
    b.plate_plan(stats, items)
    b.plate_plan(stats, items, True)
    b.gauges()
    b.inventory(stats)
    b.inventory(stats, True)
    b.motors()
    assert b.pg == 10
    num = 0
    for code, pages in STEPS.items():
        for d in pages:
            num += 1
            b.step(code, num, d)
    b.leads()
    b.signoff()
    assert b.shown == set(range(141)) and b.hardware == BOM and b.pg == 56 and num == TOTAL
    b.finish()
    print(f"{path.name} · {b.pg} pages · {num} steps · {path.stat().st_size / 1e6:.1f} MB")


if __name__ == "__main__":
    build()
