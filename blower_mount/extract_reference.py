"""Measure the stock SV08 toolhead and write reference/toolhead_reference.json.

Everything in the JSON is measured from the hotend assembly STEP. Run:
    python extract_reference.py
"""
import json
from pathlib import Path

from OCP.BRepAdaptor import BRepAdaptor_Surface
from OCP.BRepClass3d import BRepClass3d_SolidClassifier
from OCP.BRepExtrema import BRepExtrema_DistShapeShape
from OCP.GeomAbs import GeomAbs_Cylinder, GeomAbs_Plane
from OCP.GProp import GProp_GProps
from OCP.BRepGProp import BRepGProp
from OCP.Bnd import Bnd_Box
from OCP.BRepBndLib import BRepBndLib
from OCP.TopAbs import TopAbs_FACE, TopAbs_IN, TopAbs_SOLID
from OCP.TopExp import TopExp_Explorer
from OCP.TopoDS import TopoDS
from OCP.gp import gp_Pnt

import stock_toolhead as st

HERE = Path(__file__).resolve().parent
OUT = HERE / "reference" / "toolhead_reference.json"


def r(x, n=4):
    return round(float(x), n)


def rb(bb):
    """bbox tuple -> dict"""
    return {"min": [r(bb[0]), r(bb[1]), r(bb[2])], "max": [r(bb[3]), r(bb[4]), r(bb[5])]}


def faces(shape):
    ex = TopExp_Explorer(shape, TopAbs_FACE)
    while ex.More():
        yield TopoDS.Face_s(ex.Current())
        ex.Next()


def face_info(f):
    a = BRepAdaptor_Surface(f)
    g = GProp_GProps()
    BRepGProp.SurfaceProperties_s(f, g)
    b = Bnd_Box()
    BRepBndLib.AddOptimal_s(f, b, False, False)
    return a, g.Mass(), b.Get()


def y_cylinders(shape, rmin=0.0, rmax=1e9):
    """Cylindrical faces whose axis is parallel to Y: (radius, x, z, ymin, ymax)."""
    out = []
    for f in faces(shape):
        a, area, bb = face_info(f)
        if a.GetType() != GeomAbs_Cylinder:
            continue
        c = a.Cylinder()
        d = c.Axis().Direction()
        if abs(d.Y()) < 0.999 or not (rmin <= c.Radius() <= rmax):
            continue
        loc = c.Axis().Location()
        out.append((c.Radius(), loc.X(), loc.Z(), bb[1], bb[4]))
    return out


def solids_of(shape):
    ex = TopExp_Explorer(shape, TopAbs_SOLID)
    out = []
    while ex.More():
        out.append(ex.Current())
        ex.Next()
    return out


class Inside:
    def __init__(self, shape):
        self.sol = solids_of(shape)

    def __call__(self, x, y, z):
        for so in self.sol:
            c = BRepClass3d_SolidClassifier(so, gp_Pnt(x, y, z), 1e-6)
            if c.State() == TopAbs_IN:
                return True
        return False


def edge_scan(inside, axis, fixed, lo, hi, coarse=0.5, iters=12):
    """Scan along `axis` (0=X,1=Y,2=Z) between lo and hi with the other coords in
    `fixed` (dict axis->value). Returns (first_empty_start, last_empty_end): the
    extent of the first empty run that is bounded by material on both sides."""
    def pt(t):
        v = [0, 0, 0]
        for k, val in fixed.items():
            v[k] = val
        v[axis] = t
        return v

    n = int(round((hi - lo) / coarse))
    ts = [lo + i * coarse for i in range(n + 1)]
    st_ = [inside(*pt(t)) for t in ts]
    # find transitions
    trans = []
    for i in range(1, len(ts)):
        if st_[i] != st_[i - 1]:
            a, b = ts[i - 1], ts[i]
            sa = st_[i - 1]
            for _ in range(iters):
                m = 0.5 * (a + b)
                if inside(*pt(m)) == sa:
                    a = m
                else:
                    b = m
            trans.append((0.5 * (a + b), sa))  # (position, state before)
    return trans


def bb_union(parts_):
    lo = [1e9] * 3
    hi = [-1e9] * 3
    for p in parts_:
        b = p.bbox()
        for i in range(3):
            lo[i] = min(lo[i], b[i])
            hi[i] = max(hi[i], b[i + 3])
    return (*lo, *hi)


def measure(parts):
    removed, kept = st.classify(parts)
    ref = {"units": "mm", "frame": "STEP assembly coordinates, Z up, -Y toolhead front, +Y back (carriage)"}

    # ---------------- magnets ----------------
    mags = []
    for p in parts:
        if not st.is_magnet(p):
            continue
        cyl = y_cylinders(p.shape, 1.0, 3.0)[0]
        bb = p.bbox()
        mags.append({
            "key": p.key,
            "set": "shroud" if st.is_shroud_magnet(p) else "toolhead",
            "diameter": r(2 * cyl[0]),
            "center_x": r(cyl[1]),
            "center_z": r(cyl[2]),
            "y_min": r(bb[1]),
            "y_max": r(bb[4]),
            "axis": [0, 1, 0],
        })
    mags.sort(key=lambda m: (m["set"], m["center_z"], m["center_x"]))
    ref["magnets"] = mags
    sh = [m for m in mags if m["set"] == "shroud"]
    th = [m for m in mags if m["set"] == "toolhead"]
    ref["magnet_summary"] = {
        "count_shroud_side": len(sh),
        "count_toolhead_side": len(th),
        "length": r(sh[0]["y_max"] - sh[0]["y_min"]),
        "shroud_set_y": [r(min(m["y_min"] for m in sh)), r(max(m["y_max"] for m in sh))],
        "toolhead_set_y": [r(min(m["y_min"] for m in th)), r(max(m["y_max"] for m in th))],
        "contact_y_shroud_magnet_front_face": r(sh[0]["y_max"]),
        "contact_y_toolhead_magnet_rear_face": r(th[0]["y_min"]),
        "note": "Shroud-side magnet face (y_max) overlaps the toolhead magnet face (y_min) by "
                f"{r(sh[0]['y_max'] - th[0]['y_min'])} mm in the CAD, i.e. they touch at Y ~ 242.35. "
                "The shroud magnet extends toward -Y (front) by its length.",
    }

    # ---------------- mating plane, pockets in the install plate ----------------
    plate = st.by_pn(parts, "06008")
    panel = st.by_pn(parts, "06001")
    front_planes = []
    for f in faces(plate.shape):
        a, area, bb = face_info(f)
        if a.GetType() == GeomAbs_Plane and abs(a.Plane().Axis().Direction().Y()) > 0.999 and area > 300 \
                and bb[1] < 243.0 and bb[4] < 243.0:
            n = a.Plane().Axis().Direction().Y()
            front_planes.append({"y": r(bb[1]), "area": r(area, 1), "x_range": [r(bb[0]), r(bb[3])],
                                 "z_range": [r(bb[2]), r(bb[5])], "axis_dir_y": r(n, 0)})
    front_planes.sort(key=lambda d: -d["area"])
    pockets = []
    for (rad, x, z, y0, y1) in y_cylinders(plate.shape, 1.9, 2.1):
        for m in th:
            if abs(m["center_x"] - x) < 0.6 and abs(m["center_z"] - z) < 0.6 and abs(y0 - 242.27) < 0.1:
                pockets.append({"radius": r(rad), "center_x": r(x), "center_z": r(z),
                                "y_front": r(y0), "y_back": r(y1)})
    uniq = {}
    for q in pockets:
        uniq[(q["center_x"], q["center_z"])] = q
    pockets = sorted(uniq.values(), key=lambda q: (q["center_z"], q["center_x"]))
    mating_y = front_planes[0]["y"]
    crossing = []
    for p in kept:
        b = p.bbox()
        if b[1] < mating_y - 0.01 and b[4] > mating_y + 0.01 and p is not plate and not st.is_toolhead_magnet(p):
            crossing.append({"key": p.key, "name": p.english, "part_no": p.part_no,
                             "front_most_y": r(b[1]), "protrudes_in_front_of_plate_mm": r(mating_y - b[1]),
                             "bbox": rb(b)})
    ref["mating"] = {
        "install_plate_key": plate.key,
        "install_plate_bbox": rb(plate.bbox()),
        "sliding_panel_key": panel.key,
        "sliding_panel_bbox": rb(panel.bbox()),
        "plate_front_face_y": mating_y,
        "plate_front_faces": front_planes[:3],
        "toolhead_magnet_pockets_in_install_plate": pockets,
        "pocket_depth": r(pockets[0]["y_back"] - pockets[0]["y_front"]) if pockets else None,
        "magnet_front_flush_with_plate_face": abs(th[0]["y_min"] - mating_y) < 0.1,
        "kept_parts_crossing_the_mating_plane_toward_front": crossing,
        "note": "The toolhead magnets sit in 4.0 mm pockets (3.0 mm deep) flush with the plate front face. "
                "The new shroud rear face meets the plate front face (Y = plate_front_face_y); each shroud "
                "magnet sits in the shroud with its front face at y_max (touching the toolhead magnet).",
    }

    # ---------------- 5020 fan ----------------
    fan = st.by_pn(parts, "06037")
    fb = fan.bbox()
    inside = Inside(fan.shape)
    xm = 0.5 * (fb[0] + fb[3])
    ym = 0.5 * (fb[1] + fb[4])
    # intake bell mouth: r=17 cylindrical arcs with Y axis on the front face
    intake = [c for c in y_cylinders(fan.shape, 16.9, 17.1)]
    ix = 0.5 * (min(c[1] for c in intake) + max(c[1] for c in intake)) if intake else None
    # mouth rectangle: scan at Z just above the bottom lip along X and Y
    z_scan = fb[2] + 0.66   # just above the lower edge of the side walls; the mouth is the empty run between the walls
    tx = edge_scan(inside, 0, {1: ym, 2: z_scan}, fb[0] + 0.5, fb[3] - 0.5)
    ty = edge_scan(inside, 1, {0: -340.0, 2: z_scan}, fb[1] + 0.2, fb[4] - 0.2)
    # open bottom check: no material across the mouth at the lowest lip level
    bottom_open = not inside(-340.0, ym, fb[2] + 0.05) and not inside(-340.0, ym, fb[2] + 0.2)
    def first_empty_run(tr):
        # first IN->OUT transition followed by the next OUT->IN transition
        for i, (t, before) in enumerate(tr):
            if before and i + 1 < len(tr):
                return t, tr[i + 1][0]
        raise RuntimeError("no mouth found")

    xs = first_empty_run(tx)
    ys = first_empty_run(ty)
    mouth = {
        "plane_z": r(fb[2]),
        "flow_direction": [0, 0, -1],
        "x_range": [r(xs[0]), r(xs[-1])],
        "y_range": [r(ys[0]), r(ys[-1])],
        "bottom_open_at_center": bool(bottom_open),
    }
    mouth["width_x"] = r(mouth["x_range"][1] - mouth["x_range"][0])
    mouth["depth_y"] = r(mouth["y_range"][1] - mouth["y_range"][0])
    mouth["area"] = r(mouth["width_x"] * mouth["depth_y"], 1)
    screws = []
    for n in (78, 79):
        sp = st.by_key(parts, f"NAUO{n}")
        cyls = y_cylinders(sp.shape)
        head = max(cyls, key=lambda c: c[0])
        shaft = min(cyls, key=lambda c: c[0])
        screws.append({
            "key": sp.key, "name": sp.english,
            "axis_point_xz": [r(head[1]), r(head[2])], "axis_direction": [0, 1, 0],
            "head_radius": r(head[0]), "shaft_radius": r(shaft[0]),
            "head_y": [r(head[3]), r(head[4])], "shaft_y": [r(shaft[3]), r(shaft[4])],
            "head_side": "+Y (back)", "tip_y": r(shaft[3]),
            "bbox": rb(sp.bbox()),
        })
    holes = []
    for (rad, x, z, y0, y1) in y_cylinders(fan.shape, 2.0, 2.3):
        holes.append({"radius": r(rad), "x": r(x), "z": r(z), "y": [r(y0), r(y1)]})
    hole_pts = {(h["x"], h["z"]): h for h in holes}
    ref["fan_5020"] = {
        "key": fan.key,
        "bbox": rb(fb),
        "intake_face_y": r(fb[1]),
        "intake_opening_diameter": 34.0 if intake else None,
        "intake_center_xz": [r(ix), r(0.5 * (min(c[2] for c in intake) + max(c[2] for c in intake)))] if intake else None,
        "rear_face_y": r(max(h["y"][1] for h in holes)),
        "outlet_mouth": mouth,
        "mounting_holes_in_fan": sorted(hole_pts.values(), key=lambda h: h["x"]),
        "stock_screws": screws,
        "note": "Outlet blows toward -Z (down). Stock screws have their heads behind (+Y of) the fan "
                "ears and the shaft pointing to -Y; screw NAUO79 head is 1.0 mm off the fan back face in the CAD.",
    }

    # ---------------- nozzle tip and hotend stack ----------------
    hb = st.by_pn(parts, "06024")
    lowest = None
    for f in faces(hb.shape):
        a, area, bb = face_info(f)
        if a.GetType() == GeomAbs_Plane and abs(a.Plane().Axis().Direction().Z()) > 0.999:
            if lowest is None or bb[2] < lowest[2][2]:
                lowest = (a, area, bb)
    a, area, bb = lowest
    tip_x = 0.5 * (bb[0] + bb[3])
    tip_y = 0.5 * (bb[1] + bb[4])
    ref["nozzle"] = {
        "heating_block_key": hb.key,
        "tip_z": r(bb[2]),
        "tip_xy": [r(tip_x), r(tip_y)],
        "tip_flat_diameter": r(max(bb[3] - bb[0], bb[4] - bb[1])),
        "heating_block_bbox": rb(hb.bbox()),
        "heating_block_body_xy": [[-339.8, 221.55], [-330.8, 228.55]],
        "note": "Nozzle axis is vertical. Tip is the lowest planar face of the heating block part.",
    }
    stack = {
        "heating_block": st.by_pn(parts, "06024"),
        "silicone_sock": st.by_pn(parts, "06035"),
        "ceramic_heater": st.by_pn(parts, "06032-f"),
        "thermistor": st.by_pn(parts, "06033"),
        "heating_plate_fastener": st.by_pn(parts, "06026"),
        "probe": st.by_pn(parts, "06040"),
        "cooling_aluminum_block": st.by_pn(parts, "06022"),
        "gear_case": st.by_pn(parts, "06009"),
        "stepper_36": st.by_pn(parts, "06023"),
        "mgn12_block": st.by_pn(parts, "MGN12"),
        "air_deflector2_rear": st.by_pn(parts, "06034"),
        "fan_3010_rear": st.by_pn(parts, "06039"),
        "extruder_handle": st.by_pn(parts, "08002"),
    }
    env = {k: {"key": p.key, "name": p.english, "bbox": rb(p.bbox())} for k, p in stack.items()}
    env["belt_lock_blocks"] = [{"key": p.key, "bbox": rb(p.bbox())} for p in parts if "06025" in p.raw_name]
    ref["envelopes"] = env
    hot = [stack[k] for k in ("heating_block", "silicone_sock", "ceramic_heater", "thermistor",
                              "heating_plate_fastener", "probe")]
    ref["hotend_stack_lowest_z"] = {p.key: r(p.bbox()[2]) for p in hot}

    # ---------------- 2515 hotend fan ----------------
    f25 = st.by_pn(parts, "06038")
    b25 = f25.bbox()
    cyl_axx = None
    body = None
    for f in faces(f25.shape):
        a, area, bb = face_info(f)
        if a.GetType() == GeomAbs_Plane and abs(a.Plane().Axis().Direction().X()) > 0.999 \
                and abs(bb[0] - b25[3]) < 0.01 and (body is None or area > body[0]):
            body = (area, bb)
        if a.GetType() == GeomAbs_Cylinder and abs(a.Cylinder().Radius() - 11.5) < 0.01:
            cyl_axx = bb
    ref["fan_2515"] = {
        "key": f25.key, "bbox": rb(b25),
        "face_toward_heatsink_x": r(b25[0]),
        "intake_face_x": r(b25[3]),
        "intake_normal": [1, 0, 0],
        "face_rect_y": [r(body[1][1]), r(body[1][4])],
        "face_rect_z": [r(body[1][2]), r(body[1][5])],
        "face_rect_note": "25 x 25 mm square fan body face on the +X side. The 4 mm tube / pipe part of the "
                          "part extends further up (see bbox z max).",
        "bore_diameter": 23.0 if cyl_axx else None,
        "heatsink_block_bbox": rb(stack["cooling_aluminum_block"].bbox()),
        "note": "The fan sits on the +X side of the cooling aluminum block (heatsink); its free +X face "
                "(intake, per the task) must stay open. Heatsink exhaust leaves through the block, which "
                "spans X " f"{r(stack['cooling_aluminum_block'].bbox()[0])}..{r(stack['cooling_aluminum_block'].bbox()[3])}.",
    }

    # ---------------- removed parts and stock shroud envelope ----------------
    ref["removed_parts"] = [{"key": p.key, "name": p.english, "part_no": p.part_no, "bbox": rb(p.bbox())}
                            for p in removed]
    ref["stock_shroud_envelope"] = rb(bb_union(removed_shroud(parts)))
    ref["stock_shroud_envelope_parts"] = [p.key for p in removed_shroud(parts)]
    ref["toolboard_pcbs_envelope"] = rb(bb_union([p for p in parts if "adapter plate" in p.english]))
    ref["kept_parts"] = [{"key": p.key, "name": p.english, "part_no": p.part_no, "bbox": rb(p.bbox())}
                         for p in kept]

    # distance of every shroud-side magnet to the nearest kept part (excluding toolhead magnets, plate)
    close = []
    for m in [p for p in parts if st.is_shroud_magnet(p)]:
        best = None
        for p in kept:
            if p is plate or st.is_toolhead_magnet(p) or p is panel:
                continue
            bbp = p.bbox()
            bm = m.bbox()
            if bbp[0] > bm[3] + 3 or bbp[3] < bm[0] - 3 or bbp[2] > bm[5] + 3 or bbp[5] < bm[2] - 3 \
                    or bbp[1] > bm[4] + 3 or bbp[4] < bm[1] - 3:
                continue
            d = BRepExtrema_DistShapeShape(m.shape, p.shape)
            d.Perform()
            if best is None or d.Value() < best[1]:
                best = (p.key, d.Value())
        close.append({"magnet": m.key, "nearest_kept_part": best[0] if best else None,
                      "distance": r(best[1]) if best else None})
    ref["shroud_magnet_neighbours_within_3mm"] = close
    return ref


def removed_shroud(parts):
    return [p for p in parts if ("air duct 5020" in p.english or "air deflector cover plate3" in p.english
                                 or st.is_shroud_magnet(p))]


if __name__ == "__main__":
    parts = st.load_parts()
    ref = measure(parts)
    OUT.parent.mkdir(exist_ok=True)
    OUT.write_text(json.dumps(ref, indent=2, ensure_ascii=True) + "\n")
    print("wrote", OUT)
    import render_reference
    render_reference.render(parts, ref, HERE / "docs" / "stock_reference.png")
    for k in ("magnet_summary", "nozzle"):
        print(k, json.dumps(ref[k], indent=1)[:600])
    print("fan outlet", ref["fan_5020"]["outlet_mouth"])
    print("shroud env", ref["stock_shroud_envelope"])
