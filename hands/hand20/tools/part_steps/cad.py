"""Read, write and compare single parts. All shapes and transforms in mm."""

from __future__ import annotations

import re

import cadquery as cq
import numpy as np
from OCP.Bnd import Bnd_Box
from OCP.BRepBndLib import BRepBndLib
from OCP.BRepBuilderAPI import BRepBuilderAPI_Transform
from OCP.gp import gp_Trsf
from OCP.IFSelect import IFSelect_ReturnStatus
from OCP.Interface import Interface_Static
from OCP.STEPCAFControl import STEPCAFControl_Writer
from OCP.STEPControl import STEPControl_StepModelType
from OCP.TCollection import TCollection_ExtendedString
from OCP.TDataStd import TDataStd_Name
from OCP.TDocStd import TDocStd_Document
from OCP.XCAFApp import XCAFApp_Application
from OCP.XCAFDoc import XCAFDoc_ColorType, XCAFDoc_DocumentTool
from scipy.optimize import linear_sum_assignment

FACE_TOLERANCE = 0.005  # mm, face centroids and square root of face area
CENTRE_TOLERANCE = 0.001  # mm


def volume_tolerance(volume):
    return max(0.001, 1e-5 * volume)


def moved(shape, matrix):
    """Bake a rigid transform into the geometry, with no placement left over."""
    tr = gp_Trsf()
    tr.SetValues(*np.asarray(matrix, float)[:3].ravel().tolist())
    return cq.Shape.cast(BRepBuilderAPI_Transform(shape.wrapped, tr, True).Shape())


class Measured:
    """Seam-independent description of a placed shape, compared by value."""

    def __init__(self, shape):
        self.shape = shape
        self.valid = shape.isValid()
        self.solids = len(shape.Solids())
        self.volume = shape.Volume(1e-6)
        self.centre = np.array(shape.Center().toTuple())
        faces = [(*f.Center().toTuple(), np.sqrt(f.Area())) for f in shape.Faces()]
        self.faces = np.array(faces).reshape(-1, 4)

    def bounds(self):
        """Exact limits of the CAD, without mesh or tolerance padding."""
        box = Bnd_Box()
        BRepBndLib.AddOptimal_s(self.shape.wrapped, box, False, False)
        return [list(box.CornerMin().Coord()), list(box.CornerMax().Coord())]

    def mesh_bounds(self, tolerance=0.02):
        """Surface limits from fine tessellation, immune to BSpline pole overshoot."""
        verts, _ = self.shape.tessellate(tolerance)
        pts = np.array([[v.x, v.y, v.z] for v in verts])
        return [pts.min(0).tolist(), pts.max(0).tolist()]

    def compare(self, other):
        """Return measured deltas, or raise. Face positions expose a wrong turn
        or a mirrored part that leaves volume and centroid unchanged."""
        if not (self.valid and other.valid):
            raise ValueError("invalid CAD")
        if (self.solids, len(self.faces)) != (other.solids, len(other.faces)):
            raise ValueError(
                f"{self.solids} solids and {len(self.faces)} faces, expected "
                f"{other.solids} and {len(other.faces)}"
            )
        volume = abs(self.volume - other.volume)
        centre = float(np.linalg.norm(self.centre - other.centre))
        gap = np.linalg.norm(self.faces[:, None] - other.faces[None], axis=-1)
        face = float(gap[linear_sum_assignment(gap)].max())
        delta = {"volume_mm3": volume, "centre_mm": centre, "face_mm": face}
        if (
            volume > volume_tolerance(other.volume)
            or centre > CENTRE_TOLERANCE
            or face > FACE_TOLERANCE
        ):
            raise ValueError(", ".join(f"{k} off by {v:.6g}" for k, v in delta.items()))
        return delta


def read_assembly(path):
    """Map each unique component name to its shape in assembly world space."""
    parts = {}
    for shape, node, location, _ in cq.Assembly.importStep(str(path), unit="MM"):
        name = node.rsplit("/", 1)[-1]
        if name in parts:
            raise ValueError(f"{path.name}: repeated component {name}")
        parts[name] = shape.moved(location)
    return parts


def write_part(path, shape, name, color, description):
    """Write one named, colored product. It opens as a part, not an assembly."""
    doc = TDocStd_Document(TCollection_ExtendedString("XmlOcaf"))
    XCAFApp_Application.GetApplication_s().InitDocument(doc)
    XCAFDoc_DocumentTool.SetLengthUnit_s(doc, 0.001)
    # OCCT nests a bare solid or nested compound in a second product. A flat
    # compound of solids always writes as a single named product.
    solids = shape.Solids()
    whole = cq.Compound.makeCompound(solids) if solids else (
        shape if shape.ShapeType() == "Compound" else cq.Compound.makeCompound([shape])
    )
    label = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main()).AddShape(whole.wrapped, False)
    TDataStd_Name.Set_s(label, TCollection_ExtendedString(name))
    XCAFDoc_DocumentTool.ColorTool_s(doc.Main()).SetColor(
        label, cq.Color(color).wrapped, XCAFDoc_ColorType.XCAFDoc_ColorGen
    )
    writer = STEPCAFControl_Writer()
    writer.SetColorMode(True)
    writer.SetNameMode(True)
    for key in ("xstep.cascade.unit", "write.step.unit"):
        Interface_Static.SetCVal_s(key, "MM")
    nested = Interface_Static.IVal_s("write.step.assembly")
    Interface_Static.SetIVal_s("write.step.assembly", 0)
    try:
        writer.Transfer(doc, STEPControl_StepModelType.STEPControl_AsIs)
    finally:
        Interface_Static.SetIVal_s("write.step.assembly", nested)
    if writer.Write(str(path)) != IFSelect_ReturnStatus.IFSelect_RetDone:
        raise OSError(f"could not write {path.name}")
    text = path.read_text()
    head, data = text.split("ENDSEC;", 1)
    head, described = re.subn(
        r"FILE_DESCRIPTION\(\(.*?\)", f"FILE_DESCRIPTION(('{description}')", head, flags=re.S
    )
    # OCCT embeds the wall-clock time. Use the exporter's fixed epoch.
    head, stamped = re.subn(r"'\d{4}-\d\d-\d\dT[0-9:]{8}'", "'1970-01-01T00:00:00'", head)
    if (described, stamped) != (1, 1):
        raise ValueError(f"unexpected STEP header in {path.name}")
    path.write_text(head + "ENDSEC;" + data)


def read_part(path, name):
    """Reopen a part file from disk and confirm its unit and product name."""
    text = path.read_text()
    if re.findall(r"PRODUCT\('([^']*)'", text) != [name]:
        raise ValueError(f"{path.name}: not a single product named {name}")
    if "SI_UNIT(.MILLI.,.METRE.)" not in text:
        raise ValueError(f"{path.name}: not in millimetres")
    shapes = cq.importers.importStep(str(path)).vals()
    return shapes[0] if len(shapes) == 1 else cq.Compound.makeCompound(shapes)
