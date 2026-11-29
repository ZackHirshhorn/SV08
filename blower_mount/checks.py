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
WINDOW_DEPTH = 10.0   # depth of the air windows in front of the 2515 intake / heatsink exhaust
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


def windows(ref):
    """Air windows that must stay free of the new part (name -> (x0,x1,y0,y1,z0,z1))."""
    f = ref["fan_2515"]
    hs = f["heatsink_block_bbox"]
    y0, y1 = f["face_rect_y"]
    z0, z1 = f["face_rect_z"]
    x_in = f["intake_face_x"]
    return {
        # 25 x 25 mm in front of the 2515 intake (+X face), WINDOW_DEPTH deep
        "2515_intake": (x_in, x_in + WINDOW_DEPTH, y0, y1, z0, z1),
        # exhaust side of the heatsink block (-X side), WINDOW_DEPTH deep
        "heatsink_exhaust": (hs["min"][0] - WINDOW_DEPTH, hs["min"][0], hs["min"][1], hs["max"][1],
                             hs["min"][2], hs["max"][2]),
    }


def window_blockage(shape, ref):
    """Volume of the new part inside each air window (0 = free)."""
    import cadquery as cq
    out = {}
    for name, (x0, x1, y0, y1, z0, z1) in windows(ref).items():
        box = cq.Solid.makeBox(x1 - x0, y1 - y0, z1 - z0, cq.Vector(x0, y0, z0)).wrapped
        out[name] = intersection_volume(shape, box)
    return out


def envelope_violations(bb, ref, grow_x=3.0, grow_front=3.0, grow_z_top=1.0):
    """bb = (xmin, ymin, zmin, xmax, ymax, zmax). Stock shroud envelope grown by <= 3 mm in X and
    towards the front, 1 mm on top (the walls around the top magnets), nothing at the back or
    bottom beyond the outlet limit (nozzle tip - 1.5 mm)."""
    env = ref["stock_shroud_envelope"]
    lo, hi = env["min"], env["max"]
    z_lim = ref["nozzle"]["tip_z"] - 1.5
    bad = []
    if bb[0] < lo[0] - grow_x: bad.append(("xmin", bb[0], lo[0] - grow_x))
    if bb[3] > hi[0] + grow_x: bad.append(("xmax", bb[3], hi[0] + grow_x))
    if bb[1] < lo[1] - grow_front: bad.append(("ymin", bb[1], lo[1] - grow_front))
    if bb[4] > hi[1] + 1e-6: bad.append(("ymax", bb[4], hi[1]))
    if bb[2] < z_lim - 1e-6: bad.append(("zmin", bb[2], z_lim))
    if bb[5] > hi[2] + grow_z_top: bad.append(("zmax", bb[5], hi[2] + grow_z_top))
    return bad
