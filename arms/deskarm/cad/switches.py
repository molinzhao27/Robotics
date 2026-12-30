"""Generate a 35-switch test bed for the fixed-corner contact."""

from xml.etree import ElementTree as ET

from deskarm.geometry import ROOT
from deskarm.keypad import KEY_X, POSITIONS
from deskarm.settings import XML

from .mjcf import add


def create():
    model = ET.parse(XML)
    root = model.getroot()
    root.set("model", "Deskarm corner press")
    world = root.find("worldbody")
    world.remove(world.find('site[@name="target"]'))
    world.remove(world.find('body[@name="block"]'))
    add(
        world,
        "geom",
        name="switch_pcb",
        type="box",
        pos=[KEY_X / 1000.0, 0, 0.0045],
        size=[0.050, 0.069, 0.0045],
        contype=1,
        conaffinity=6,
        rgba=[0.12, 0.14, 0.18, 1],
    )
    for i, (x, y) in enumerate(POSITIONS):
        body = add(
            world, "body", name=f"button{i + 1}", gravcomp=1, pos=[x / 1000, y / 1000, 0.0155]
        )
        add(
            body,
            "joint",
            name=f"travel{i + 1}",
            type="slide",
            axis=[0, 0, -1],
            range=[0, 0.0035],
            stiffness=205,
            damping=0.9,
            solreflimit=[0.004, 1],
            springref=0,
        )
        add(
            body,
            "geom",
            type="box",
            name=f"key{i + 1}",
            size=[0.0085, 0.0085, 0.0015],
            mass=0.002,
            contype=1,
            conaffinity=6,
            rgba=[0.3, 0.36, 0.4, 1],
            solref=[0.004, 1],
        )
        add(
            body,
            "geom",
            type="box",
            name=f"plunger{i + 1}",
            size=[0.004, 0.004, 0.0025],
            mass=0.0001,
            pos=[0, 0, -0.004],
            contype=0,
            conaffinity=0,
            rgba=[0.2, 0.24, 0.28, 1],
        )
    ET.indent(model, space="  ")
    (ROOT / "sim/keypad.xml").write_text(ET.tostring(root, encoding="unicode") + "\n")


if __name__ == "__main__":
    create()
