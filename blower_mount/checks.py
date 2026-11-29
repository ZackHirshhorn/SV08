"""Geometry self checks of the blower mount against the stock toolhead.

All distances are exact (BRepExtrema) and all overlaps are exact boolean
volumes. Parts are prefiltered by bounding box because the stock assembly has
81 kept parts and the booleans are slow.
"""
from __future__ import annotations

from OCP.Bnd import Bnd_Box
from OCP.BRepAlgoAPI import BRepAlgoAPI_Common
from OCP.BRepBndLib import BRepBndLib
from OCP.BRepExtrema import BRepExtrema_DistShapeShape
from OCP.GProp import GProp_GProps
from OCP.BRepGProp import BRepGProp

import stock_toolhead as st

# Reference parts by instance key (see reference/toolhead_reference.json)
HOT = ("NAUO20", "NAUO21", "NAUO30", "NAUO31", "NAUO32")   # block, fastener, heater, thermistor, sock
PROBE = "NAUO35"
FAN_5020 = "NAUO46"
MATING = ("NAUO5", "NAUO26", "NAUO27", "NAUO28", "NAUO29")   # install plate + toolhead magnets: intended contact
MATING_MAX_GAP = 0.3
FAN_SCREWS = ("NAUO78", "NAUO79")   # stock screws that thread into the pins by design
HOT_CLEARANCE = 4.0
OTHER_CLEARANCE = 1.5


def _bbox(shape):
    b = Bnd_Box()
    BRepBndLib.AddOptimal_s(shape, b, False, False)
    return b.Get()


def _overlap_box(a, b, margin):
    return (a[0] < b[3] + margin and a[3] > b[0] - margin and
            a[1] < b[4] + margin and a[4] > b[1] - margin and
            a[2] < b[5] + margin and a[5] > b[2] - margin)


def volume(shape):
    g = GProp_GProps()
    BRepGProp.VolumeProperties_s(shape, g)
    return g.Mass()


def distance(a, b):
    d = BRepExtrema_DistShapeShape(a, b)
    d.Perform()
    return d.Value() if d.IsDone() else float("nan")


def intersection_volume(shape, other):
    c = BRepAlgoAPI_Common(shape, other)
    if not c.IsDone():
        return float("nan")
    return volume(c.Shape())


def run(shape, parts, deep=True):
    """Return dict with distances / overlaps of `shape` (OCP shape) vs the kept stock parts."""
    _, kept = st.classify(parts)
    sb = _bbox(shape)
    out = {"min_distance": {}, "intersections": {}}
    near = [p for p in kept if _overlap_box(sb, p.bbox(), OTHER_CLEARANCE + 0.5)]
    for p in near:
        d = distance(shape, p.shape)
        out["min_distance"][p.key] = (d, p.english)
        if d < 1e-6:
            out["intersections"][p.key] = (intersection_volume(shape, p.shape), p.english)
    # hot parts and probe: distance even when the bbox prefilter said "far"
    for key in HOT + (PROBE,):
        if key not in out["min_distance"]:
            p = st.by_key(parts, key)
            out["min_distance"][key] = (distance(shape, p.shape), p.english)
    return out


def summarize(res):
    """Violations of the clearance rules (empty list if all fine)."""
    bad = []
    for key, (d, name) in res["min_distance"].items():
        if key in FAN_SCREWS:
            continue                      # screws thread into the pilot holes by design
        if key in MATING:
            v = res["intersections"].get(key, (0.0, ""))[0]
            if v > 1e-3 or d > MATING_MAX_GAP:
                bad.append((key, name, d, MATING_MAX_GAP))
            continue
        if key == FAN_5020:
            # the blower rests on the deck (contact is intended), overlap is not
            v = res["intersections"].get(key, (0.0, ""))[0]
            if v > 1e-3:
                bad.append((key, name, -v, 0.0))
            continue
        need = HOT_CLEARANCE if key in HOT else OTHER_CLEARANCE
        if d < need:
            bad.append((key, name, d, need))
    return bad
