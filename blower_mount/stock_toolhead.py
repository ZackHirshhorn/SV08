"""Load the stock SV08 hotend assembly STEP and classify its parts.

Coordinates are the STEP assembly coordinates (mm): Z up, -Y is the front of
the toolhead (5020 fan side), +Y is the back (carriage).

Part names in the STEP are GBK-mangled, but they end with an English
description. Parts are keyed by their instance label (NAUOn).
"""
import re
from dataclasses import dataclass
from pathlib import Path

from OCP.STEPCAFControl import STEPCAFControl_Reader
from OCP.TDocStd import TDocStd_Document
from OCP.TCollection import TCollection_ExtendedString
from OCP.XCAFDoc import XCAFDoc_DocumentTool
from OCP.TDF import TDF_LabelSequence, TDF_Label
from OCP.TDataStd import TDataStd_Name
from OCP.TopLoc import TopLoc_Location
from OCP.Bnd import Bnd_Box
from OCP.BRepBndLib import BRepBndLib

REPO = Path(__file__).resolve().parent.parent
STEP_PATH = next((REPO / "STEP").glob("JXHSV08-06000*hotend assembly planetary.step"))

# Shroud-side magnets live at Y 239.4..242.4, toolhead-side magnets at 242.3..245.3.
SHROUD_MAGNET_YMIN_MAX = 241.0  # magnet Y-min below this: shroud-side set


@dataclass
class Part:
    nauo: int          # instance number, e.g. 22 for NAUO22
    raw_name: str      # mangled full name
    english: str       # trailing ASCII part of the name
    part_no: str       # e.g. JXHSV08-06028-a (empty if none)
    shape: object      # TopoDS_Shape located in assembly coordinates

    def bbox(self):
        # Tight bounding box (no triangulation / tolerance inflation).
        if not hasattr(self, "_bb"):
            b = Bnd_Box()
            BRepBndLib.AddOptimal_s(self.shape, b, False, False)
            self._bb = b.Get()
        return self._bb  # xmin, ymin, zmin, xmax, ymax, zmax

    @property
    def key(self):
        return f"NAUO{self.nauo}"


def _name(lab):
    a = TDataStd_Name()
    return a.Get().ToExtString() if lab.FindAttribute(TDataStd_Name.GetID_s(), a) else "?"


def _english(raw):
    m = re.search(r"[^\x00-\x7f]", raw[::-1])
    tail = raw if m is None else raw[len(raw) - m.start():]
    return tail.strip()


def load_parts(path=STEP_PATH):
    """Return a list of Part (all 90 leaf instances) in assembly coordinates."""
    doc = TDocStd_Document(TCollection_ExtendedString("doc"))
    rd = STEPCAFControl_Reader()
    rd.SetNameMode(True)
    rd.ReadFile(str(path))
    rd.Transfer(doc)
    st = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
    parts = []

    def walk(lab, loc, inst_name):
        ref = TDF_Label()
        if st.IsReference_s(lab):
            inst_name = _name(lab)
            st.GetReferredShape_s(lab, ref)
            loc = loc.Multiplied(st.GetLocation_s(lab))
            lab = ref
        if st.IsAssembly_s(lab):
            ch = TDF_LabelSequence()
            st.GetComponents_s(lab, ch)
            for i in range(1, ch.Length() + 1):
                walk(ch.Value(i), loc, inst_name)
        else:
            raw = _name(lab)
            m = re.match(r"NAUO(\d+)", inst_name)
            n = int(m.group(1)) if m else len(parts) + 1
            pn = re.match(r"(JX[A-Z0-9]+-[0-9\-]+-[a-z]|JXH\w+-\d+-\w)", raw)
            parts.append(Part(n, raw, _english(raw), pn.group(1) if pn else "",
                              st.GetShape_s(lab).Moved(loc)))

    roots = TDF_LabelSequence()
    st.GetFreeShapes(roots)
    for i in range(1, roots.Length() + 1):
        walk(roots.Value(i), TopLoc_Location(), "")
    parts.sort(key=lambda p: p.nauo)
    return parts


def is_magnet(p):
    return "magnet" in p.english and "06028" in p.raw_name


def is_shroud_magnet(p):
    return is_magnet(p) and p.bbox()[1] < SHROUD_MAGNET_YMIN_MAX


def is_toolhead_magnet(p):
    return is_magnet(p) and not is_shroud_magnet(p)


def is_removed(p):
    """Parts that leave with the stock shroud / old toolboard."""
    e = p.english
    return (
        "air duct 5020" in e
        or "air deflector cover plate3" in e
        or "adapter plate" in e      # stock toolboard PCBs
        or "wire harness2" in e
        or is_shroud_magnet(p)
    )


def classify(parts):
    """Return (removed, kept) lists."""
    removed = [p for p in parts if is_removed(p)]
    kept = [p for p in parts if not is_removed(p)]
    return removed, kept


def find(parts, *needles, part_no=None):
    out = [p for p in parts if all(n in p.english or n in p.raw_name for n in needles)]
    if part_no:
        out = [p for p in out if part_no in p.raw_name]
    return out


def find_one(parts, *needles, part_no=None):
    out = find(parts, *needles, part_no=part_no)
    if len(out) != 1:
        raise LookupError(f"{needles} matched {len(out)} parts: {[p.key for p in out]}")
    return out[0]


def by_pn(parts, pn):
    """The single part whose raw name contains the part number fragment."""
    out = [p for p in parts if pn in p.raw_name]
    if len(out) != 1:
        raise LookupError(f"{pn} matched {len(out)} parts: {[p.key for p in out]}")
    return out[0]


def by_key(parts, key):
    return next(p for p in parts if p.key == key)
