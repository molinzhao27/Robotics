"""Full-size vector calibration sheet. The near edge of the trimmed mat is at X=90."""

import cv2
import numpy as np
from reportlab.lib.colors import HexColor, black, white
from reportlab.lib.pagesizes import landscape, letter
from reportlab.lib.units import mm
from reportlab.pdfgen import canvas

from deskarm.geometry import ROOT
from deskarm.vision import BOARD_SIDE, CENTRES, DICTIONARY, MARK, TAG_SIDE

ink = HexColor("#163344")
teal = HexColor("#09776d")
thin = HexColor("#b0c9c7")
pale = HexColor("#e6f2ef")
muted = HexColor("#506875")


def label(c, u, v, txt, size=9, bold=False, color=ink, align="center"):
    c.setFillColor(color)
    c.setFont("Helvetica-Bold" if bold else "Helvetica", size / mm)
    draw = {"left": c.drawString, "center": c.drawCentredString, "right": c.drawRightString}[align]
    draw(u, v, txt)


def marker(c, u, v, idx, side):
    pixels = cv2.aruco.generateImageMarker(DICTIONARY, idx, 6)
    cell = side / 6
    c.setFillColor(black)
    c.rect(u - side / 2, v - side / 2, side, side, stroke=0, fill=1)
    c.setFillColor(white)
    for j, i in np.argwhere(pixels == 255):
        c.rect(u - side / 2 + i * cell, v + side / 2 - (j + 1) * cell, cell, cell, stroke=0, fill=1)


def make():
    path = ROOT / "output/pdf/Camera-mat.pdf"
    path.parent.mkdir(exist_ok=True, parents=True)
    pagesize = landscape(letter)
    c = canvas.Canvas(str(path), pagesize=pagesize, invariant=1)
    c.setTitle("Deskarm | Full-scale webcam mat and practice tag")

    def setup():
        c.translate(pagesize[0] / 2, pagesize[1] / 2)
        c.scale(mm, mm)

    setup()
    c.setLineWidth(0.19)
    c.setStrokeColor(thin)
    c.rect(-132, -97, 264, 194)
    for x in range(117, 258, 10):
        for y in range(-90, 91, 10):
            c.setFillColor(thin)
            c.circle(-y, x - 187, 0.26, stroke=0, fill=1)
    for s in [-1, 1]:
        c.setStrokeColor(teal)
        c.setLineWidth(0.36)
        c.setDash([2, 1.8])
        c.roundRect(s * 57 - 31, -32, 62, 60, 4)
        c.setDash([])
        label(c, s * 57, 33, "PICK   /   PLACE", 9, True, teal)
        c.setStrokeColor(thin)
        c.setLineWidth(0.35)
        c.circle(s * 65, 3, 17)
        c.setStrokeColor(teal)
        c.line(s * 65 - 4, 3, s * 65 + 4, 3)
        c.line(s * 65, -1, s * 65, 7)
        label(c, s * 65, -20, "190, " + ("+65" if s < 0 else "-65"), 8, False, muted)
    c.setFillColor(white)
    c.rect(-65, 61, 130, 17, stroke=0, fill=1)
    label(c, 0, 70, "DESKARM    /    CAMERA MAT", 15, True)
    label(c, 0, 63, "DESK PLANE     /     24 mm MARKERS     /     MILLIMETRES", 8, True, teal)
    c.setLineWidth(0.35)
    c.setStrokeColor(ink)
    for x in range(-50, 51, 10):
        c.line(x, -61, x, -58)
    c.line(-50, -60, 50, -60)
    label(c, 0, -66, "100 mm   /   Check before use", 8, True)
    label(
        c, 0, -77, "Trim at the border. Centre this edge 90 mm in front of the yaw axis.", 10, True
    )
    label(
        c,
        0,
        -83,
        "+Y to the left     /     +X away from the base     /     Print at 100%",
        9,
        False,
        muted,
    )
    for v in [97, -97]:
        c.setStrokeColor(teal)
        c.setLineWidth(0.48)
        c.line(0, v, 0, v - np.sign(v) * 7)
    for i, (x, y) in CENTRES.items():
        marker(c, -y, x - 187, i, BOARD_SIDE)
        label(c, -y, x - 187 - 18, f"{i:02d}", 8, True, muted)
    c.showPage()
    setup()
    label(c, -115, 75, "01   /   SETUP", 11, True, teal, "left")
    label(c, -115, 59, "One block, one camera", 29, True, ink, "left")
    label(
        c,
        -115,
        46,
        "Use a fixed, unmirrored view. Keep the full mat and all six black markers visible.",
        12,
        False,
        muted,
        "left",
    )
    steps = [
        (
            "01",
            "Check the scale",
            "Check the 100 mm bar. Set the near border 90 mm past the yaw axis (+X).",
        ),
        (
            "02",
            "Attach tag 10",
            "Cut the 22 mm square on the right. Centre it flat on the 24 mm block.",
        ),
        (
            "03",
            "Measure the lens",
            "Record the optical centre X, Y and height Z in millimetres from the yaw axis at desk level.",
        ),
        (
            "04",
            "Verify before use",
            "Check the empty mat first. Then centre the tagged block on either cross and compare the result.",
        ),
    ]
    for i, (num, title, desc) in enumerate(steps):
        v = 24 - 23 * i
        label(c, -115, v, num, 10, True, teal, "left")
        label(c, -102, v, title, 13, True, ink, "left")
        label(c, -102, v - 7, desc, 10, False, muted, "left")
    c.setStrokeColor(thin)
    c.setLineWidth(0.2)
    c.setDash([1, 1])
    c.rect(82, 0, 22, 22)
    c.setDash([])
    marker(c, 93, 11, MARK, TAG_SIDE)
    label(c, 93, 29, "FRONT   /   +X", 8, True, teal)
    label(c, 93, -7, "TAG 10   /   16 mm", 8, True)
    c.setFillColor(pale)
    c.roundRect(-115, -83, 230, 19, 2, stroke=0, fill=1)
    label(
        c,
        -110,
        -75,
        "A low mat error cannot detect a misplaced sheet. Check both printed coordinates independently.",
        11,
        True,
        ink,
        "left",
    )
    c.showPage()
    c.save()


if __name__ == "__main__":
    make()
