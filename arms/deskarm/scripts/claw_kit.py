"""Assemble the isolated, neutral-position claw kit and one-page fit card."""

from __future__ import annotations

import json
from dataclasses import replace
from zipfile import ZIP_DEFLATED, ZipFile

import cadquery as cq

from cad.assembly import build
from cad.export import color
from deskarm.geometry import ROOT

from .guide import BOLD, INK, MINT, MUTED, TEAL, Guide, L, R

PARTS = ("00g_tip_fit", "36_cradle", "37_hook", "38_round_tip_TPU")
JOBS = ("00_tip_fit", "04_tpu_tips", "upgrade/04_claw_only")
LABEL = "Talon"
KIT = ROOT / f"output/{LABEL}-claw.zip"
CARD = ROOT / "output/pdf/Claw-fit.pdf"
HAND = ROOT / f"assembly/{LABEL}-claw.step"


class Card(Guide):
    page_count = 1

    def draw(self):
        self.c.setTitle(f"Deskarm {LABEL} | Claw fit and installation")
        self.page(
            "J6    /    Kobra X",
            "Fit the soft sleeves",
            "Cradle 36 includes the fixed finger. Hook 37 attaches directly to the servo disc. The same TPU sleeve fits either tongue. Flip one over to keep both long edges inside the claw.",
        )
        self.box(L, 145, 267, 230, "#f0f5f5", 6)
        for body, name, col in [
            ("hand", "36_cradle", "#344956"),
            ("hand", "J6_HX-35H", "#9bb1bb"),
            ("hook", "37_hook", "#536b77"),
            ("hand", "38_round_tip_TPU", "#62bd77"),
            ("hook", "38_round_tip_TPU", "#62bd77"),
        ]:
            self.contour(self.db[body + "/" + name][0], -112, 260, 2.22, col, False)
        self.text(51, 158, "TOP    /    J6 AT CENTRE", 8.2, BOLD, MUTED)
        self.text(51, 351, "36    FIXED", 8.2, BOLD, TEAL)
        self.text(287, 158, "37    PIVOT", 8.2, BOLD, TEAL, "right")
        col = 257
        self.rule(col, 234, col, 286, TEAL)
        self.rule(col - 4, 234, col + 4, 234, TEAL)
        self.rule(col - 4, 286, col + 4, 286, TEAL)
        self.text(col + 6, 256, "24 mm", 8.7, BOLD, TEAL)
        self.box(315, 145, R - 315, 230, MINT, 6)
        self.text(329, 158, "SECTION    /    ONE TIP", 8.2, BOLD, TEAL)
        from manifold3d import Manifold

        from cad.talon import TIP, TIP_ANGLE, TOE_IN

        # True mid-plane of the two seated CAD pieces, pulled apart
        # along the finger's axis. Show the bumps and mating recesses.
        crop = Manifold.cube((40, 50, 50)).translate((-19, -25, -25))
        for name, offset, col in (
            ("37_hook", 0, "#344956"),
            ("38_round_tip_TPU", 17.5, "#62bd77"),
        ):
            part = self.db["hook/" + name][0].translate((-TIP[0], -TIP[1], 0))
            part = part.rotate((0, 0, TOE_IN - TIP_ANGLE / 2)) ^ crop
            region = part.rotate((-90, 0, 0)).slice(0)
            self.contour(region, 443 + offset * 5.5, 233, 5.5, col, False)
        self.rule(457, 233, 477, 233, TEAL, 1.4)
        self.rule(457, 233, 462, 229, TEAL, 1.4)
        self.rule(457, 233, 462, 237, TEAL, 1.4)
        self.text(339, 282, "PLA tongue", 10.9, BOLD, INK)
        self.text(339, 297, "Two snap bumps", 9.7, color=MUTED)
        self.text(481, 282, "TPU sleeve", 10.9, BOLD, INK)
        self.text(481, 297, "Slip over tip", 9.7, color=MUTED)
        self.text(329, 351, "SLIDE ALONG THE FINGER", 8.2, BOLD, TEAL)
        self.titlebar(393, "Test the fit before printing the fingers")
        estimates = json.loads((ROOT / "sim/slice.json").read_text())["plates"]
        rows = []
        for job, mat, note in zip(
            JOBS,
            ["Black PLA", "TPU", "Black PLA"],
            ["Test tongue with supports", "Sleeves, open ends down", "One cradle and one hook"],
        ):
            name = job.split("/")[-1]
            data = estimates[name]
            rows.append((name, mat, note, data["time"], f"{data['grams']:.2f} g"))
        self.table(
            418,
            [0, 105, 177, 361, 465],
            ["Project", "Spool", "Contents", "Estimate", "Material"],
            rows,
            20.5,
        )
        self.steps(
            518,
            [
                (
                    "01",
                    "Open each 3MF as a project at 100% for the Kobra X with a 0.4 mm nozzle. Match the TPU preset to your spool. The supplied 95A profile prints the sockets down, without support.",
                ),
                (
                    "02",
                    "Clear the support under 00g. Keep the two snap bumps intact. Slide one sleeve over the tongue toward the knuckle until both bumps seat. Twist and tug gently. Reject splits or looseness.",
                ),
                (
                    "03",
                    "Keep power off. Clear the holes in 12 and 29. Fit four M3 × 25 through empty 36 and 29 into 12. Install J6 shaft up, fit four rear mounts below, then add the disc and retainer.",
                ),
                (
                    "04",
                    "Clear all four seats in 37. Check thread depth and fit four M2 × 6. Slide on both sleeves, long lips inward. Check retention, the 24 mm neutral gap and cable clearance.",
                ),
            ],
            gap=8,
            size=10.3,
            lead=13.45,
        )
        self.notice(
            "Existing wrist only",
            "For a new arm, Packed 06_black_hand or split 04_black_claw already includes both jaws. Use just one set. Check horn and case fit first. Keep the arm supported and unpowered.",
            top=677,
        )
        self.c.save()


def assembled_step():
    from cad.talon import print_cap

    assembly = cq.Assembly(name=f"J6_{LABEL}_claw")
    count = 0
    for n, it in enumerate(build().items):
        if it.name not in (*PARTS[1:], "J6_HX-35H", "J6_horn", "hook_head", "claw_tie"):
            continue
        if it.name == "38_round_tip_TPU":
            it = replace(it, shape=print_cap(seated=True))
        assembly.add(it.local, name=f"{it.body}_{it.name}_{n}", color=cq.Color(*color(it.color)))
        count += len(it.local.Solids())
    assembly.export(str(HAND))
    obj = cq.importers.importStep(str(HAND)).val()
    assert len(obj.Solids()) == count and obj.isValid()
    print("Neutral assembly", count, "solids")


def kit():
    Card(CARD).draw()
    assembled_step()
    with ZipFile(KIT, "w", compression=ZIP_DEFLATED, compresslevel=8) as z:
        z.write(CARD, "01 - Claw fit.pdf")
        z.write(HAND, "CAD/" + HAND.name)
        z.write(ROOT / f"output/{LABEL}-claw.html", f"{LABEL}-claw.html")
        for job in JOBS:
            f = ROOT / "print/Kobra-X" / (job + ".3mf")
            z.write(f, "Kobra-X/" + f.name)
        for name in PARTS:
            z.write(ROOT / "print/stl" / (name + ".stl"), "STL/" + name + ".stl")
            z.write(ROOT / "assembly/parts" / (name + ".step"), "CAD/parts/" + name + ".step")
    with ZipFile(KIT) as z:
        assert not z.testzip() and len(z.namelist()) == 14
    print(KIT)


if __name__ == "__main__":
    kit()
