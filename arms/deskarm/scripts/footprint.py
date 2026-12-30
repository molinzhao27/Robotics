"""True-size deck and mat registration for checking desk space with a paper print."""

from reportlab.lib.colors import HexColor
from reportlab.lib.pagesizes import landscape, letter
from reportlab.lib.units import mm
from reportlab.pdfbase.pdfmetrics import stringWidth
from reportlab.pdfgen import canvas

from deskarm.geometry import ROOT

INK, MUTE, GREEN = "#16313d", "#536a77", "#006e65"
LIGHT, SHADE, PALE = "#a6c2c0", "#dcf1e9", "#f0f5f5"
ORIGIN = (118.0, 107.95)


def make():
    path = ROOT / "output/pdf/Desk-footprint.pdf"
    path.parent.mkdir(parents=True, exist_ok=True)
    width, height = landscape(letter)
    c = canvas.Canvas(str(path), pagesize=(width, height), invariant=True)
    c.setTitle("Deskarm | Full-size desk footprint")
    c.setAuthor("Deskarm")
    c.scale(mm, mm)
    c.translate(*ORIGIN)

    def pen(color=INK, weight=0.28, dash=()):
        c.setLineWidth(weight)
        c.setStrokeColor(HexColor(color))
        c.setDash(list(dash))

    def fill(color):
        c.setFillColor(HexColor(color))

    def label(x, y, value, size=9, color=INK, bold=False, align="center", rotation=0):
        font = "Helvetica-Bold" if bold else "Helvetica"
        w = stringWidth(value, font, size) / mm
        if rotation == 0:
            a = x - {"left": 0, "center": w / 2, "right": w}[align]
            assert 6 <= a + ORIGIN[0] <= width / mm - 6 - w, (a, w, value)
            assert 7 <= y + ORIGIN[1] <= height / mm - 6 - size / mm
        c.saveState()
        c.translate(x, y)
        c.rotate(rotation)
        fill(color)
        c.setFont(font, size / mm)
        {"left": c.drawString, "center": c.drawCentredString, "right": c.drawRightString}[align](
            0, 0, value
        )
        c.restoreState()

    label(-105, 91, "DESKARM     /     EDGE MOUNT", 12, GREEN, True, "left")
    label(
        -105,
        84,
        "Print at 100% on US Letter. Measure the 100 mm line before using the template.",
        10,
        MUTE,
        False,
        "left",
    )
    label(147, 91, "1 : 1    /    TOP VIEW", 10, MUTE, True, "right")
    # All coordinates below are physical millimetres in the yaw-axis frame.
    pen(INK, 0.49)
    c.circle(0, 0, 40)
    pen(LIGHT, 0.25)
    fill(PALE)
    c.roundRect(-85.1, -34.5, 25.1, 69, 2.2, fill=1)
    label(-72, 0, "BUSLINKER    /    OPTIONAL", 8, MUTE, True, rotation=90)
    pen(MUTE, 0.33)
    c.roundRect(-60, -36, 90, 72, 2)
    pen(GREEN, 0.26)
    fill(SHADE)
    c.roundRect(-34, -33, 60, 66, 3.5, fill=1)
    pen(GREEN, 0.3, (1.6, 1.1))
    c.roundRect(-35.8, -35.8, 35.6, 71.6, 7.3)
    pen(GREEN, 0.24, (0.85, 0.8))
    for yy in (-23.5, 23.5):
        c.circle(-18, yy, 16.5)
        c.circle(-18, yy, 1.5)
    pen(INK, 0.3)
    label(-18, 3.2, "M3 x 2", 8.8, INK, True)
    label(-18, -1, "LOWER", 8, GREEN, True)
    label(-18, -5, "35.6 x 71.6", 8.5, GREEN)
    label(11, -21, "TOP", 8, GREEN, True)
    label(11, -25, "60 x 66", 8.5, GREEN)
    pen(GREEN, 0.6)
    c.line(-38, -73, -38, 71)
    label(-41.8, 0, "ALIGN THIS LINE WITH THE DESK EDGE", 9, GREEN, True, rotation=90)
    label(-60, 45, "OUTSIDE", 9, MUTE, True)
    label(14, 45, "DESK SURFACE", 9, GREEN, True)
    pen(INK, 0.33)
    c.line(-5, 0, 60, 0)
    c.line(0, -5, 0, 5)
    c.circle(0, 0, 1.55)
    c.line(60, 0, 56, 1.8)
    c.line(60, 0, 56, -1.8)
    label(54, 4, "+X", 10, INK, True)
    label(12, 7, "Yaw axis", 10, INK, True)
    label(12, 21, "Ø80 mm", 11, INK, True)

    def dimension(x0, x1, y, value):
        pen(MUTE, 0.27)
        c.line(x0, y, x1, y)
        for x in (x0, x1):
            c.line(x, y - 2, x, y + 2)
        label((x0 + x1) / 2, y + 2.6, value, 9, MUTE, True)

    dimension(-38, 0, 53, "38 mm to centre")
    dimension(-38, 30, -53, "68 mm clear on top")
    dimension(-38, 4, -66, "42 mm below")
    pen(INK, 0.35)
    c.line(-94, 70, 6, 70)
    for x in range(-94, 7, 10):
        c.line(x, 70, x, 70 - (4 if x in (-94, -44, 6) else 2))
    label(-44, 73, "100 mm", 10, INK, True)
    pen(LIGHT, 0.24)
    c.line(-103, -78, 146, -78)
    label(
        -105,
        -85,
        "Allow 80 mm underneath plus finger room on both sides. Keep 50 mm behind the edge plus cable room and 70 mm below the top clear.",
        9.3,
        INK,
        False,
        "left",
    )
    label(
        -105,
        -92,
        "This page tests space only. Use a solid, reinforced edge. A hollow or weak top can crush or release the mount.",
        9.3,
        GREEN,
        True,
        "left",
    )
    label(100, 66, "TOP THICKNESS", 9, INK, True, "left")
    label(100, 60, "12 to 32 mm", 10, GREEN, True, "left")
    pen(INK, 0.25)
    c.line(110, 12, 110, 44)
    for i in range(33):
        if i in (12, 32):
            pen(GREEN, 0.52)
        else:
            pen(MUTE, 0.21)
        c.line(110, 44 - i, 110 + (14 if i in (12, 32) else 8 if i % 5 == 0 else 3), 44 - i)
        if i in (0, 5, 10, 12, 15, 20, 25, 30, 32):
            label(
                105 if i not in (12, 32) else 130,
                42.8 - i,
                str(i),
                8.4,
                GREEN if i in (12, 32) else MUTE,
                i in (12, 32),
            )
    for i, (txt, strong) in enumerate(
        [
            ("INSPECT FIRST", True),
            ("Check for a bevel, rail,", False),
            ("frame or drawer.", False),
            ("", False),
            ("Solid green", True),
            ("Upper TPU liner", False),
            ("", False),
            ("Dashed green", True),
            ("Lower TPU outline", False),
            ("", False),
            ("Dotted circles", True),
            ("Wheel travel", False),
            ("", False),
            ("Black circle", True),
            ("Base at full scale", False),
        ]
    ):
        label(100, -3 - 5.3 * i, txt, 9.2, INK if strong else MUTE, strong, "left")
    c.showPage()
    c.save()


if __name__ == "__main__":
    make()
