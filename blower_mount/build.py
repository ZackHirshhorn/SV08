"""Build the SV08 5020 blower mount, write exports and previews, print self checks.

    python build.py            full build with exact checks against the stock STEP (about 1 min)
    python build.py --quick    build and export only
"""
import sys
from pathlib import Path

import cadquery as cq
from OCP.Bnd import Bnd_Box
from OCP.BRepBndLib import BRepBndLib

import blower_mount as bm

HERE = Path(__file__).resolve().parent
EXPORT = HERE / "export"
DOCS = HERE / "docs"
NAME = "sv08_5020_blower_mount"
STL_TOL = 0.02
STL_ANG = 0.1


def tight_bbox(shape):
    """Exact bounding box (xmin, ymin, zmin, xmax, ymax, zmax). cadquery's BoundingBox()
    includes mesh nodes once the shape was triangulated by an export."""
    b = Bnd_Box()
    BRepBndLib.AddOptimal_s(shape.wrapped, b, False, False)
    return b.Get()


def export(sol):
    """STEP and STL in assembly coordinates, STL in print orientation."""
    EXPORT.mkdir(exist_ok=True)
    shape = sol.val()
    bb = tight_bbox(shape)
    cq.exporters.export(sol, str(EXPORT / f"{NAME}.step"))
    cq.exporters.export(sol, str(EXPORT / f"{NAME}_assembly_coords.stl"),
                        tolerance=STL_TOL, angularTolerance=STL_ANG)
    # print orientation = assembly orientation (Z up), shifted so the bed face is at Z=0
    moved = sol.translate((-bb[0], -bb[1], -bb[2]))
    cq.exporters.export(moved, str(EXPORT / f"{NAME}_print.stl"),
                        tolerance=STL_TOL, angularTolerance=STL_ANG)


def overhang_report(path, limit_deg=45.0):
    """Faces facing down steeper than limit_deg (measured from vertical), excluding the bed
    face. Near-horizontal ones are grouped into patches; the shorter side of a patch is its
    bridge span."""
    import numpy as np
    import trimesh
    from PIL import Image, ImageDraw
    from scipy.ndimage import distance_transform_edt
    m = trimesh.load(str(path))
    n, c, a = m.face_normals, m.triangles_center, m.area_faces
    over = (n[:, 2] < -np.cos(np.radians(limit_deg)) - 1e-4) & (c[:, 2] > 0.05)
    flat = over & (n[:, 2] < -0.999)
    out = {"area": float(a[over].sum()), "flat_area": float(a[flat].sum()),
           "steep_area": float(a[over & ~flat].sum()), "bed_area": float(a[(n[:, 2] < -0.999) & (c[:, 2] <= 0.05)].sum()),
           "max_bridge": 0.0, "patches": 0}
    idx = np.where(flat)[0]
    if len(idx):
        adj = m.face_adjacency
        sel = np.isin(adj, idx).all(axis=1)
        import scipy.sparse as sp
        from scipy.sparse.csgraph import connected_components
        e = adj[sel]
        g = sp.coo_matrix((np.ones(len(e)), (e[:, 0], e[:, 1])), shape=(len(n), len(n)))
        _, lab = connected_components(g, directed=False)
        for L in np.unique(lab[idx]):
            f = idx[lab[idx] == L]
            tris = m.triangles[f][:, :, :2]
            lo = tris.reshape(-1, 2).min(0)
            px = 0.1
            size = (np.ceil((tris.reshape(-1, 2).max(0) - lo) / px).astype(int) + 3)
            img = Image.new("1", (int(size[0]), int(size[1])), 0)
            dr = ImageDraw.Draw(img)
            for t in tris:
                dr.polygon([tuple(((q - lo) / px + 1).tolist()) for q in t], fill=1)
            # widest unsupported disc inside the patch = longest bridge across it
            dist = distance_transform_edt(np.array(img))
            out["max_bridge"] = max(out["max_bridge"], float(2 * dist.max() * px))
            out["patches"] += 1
    return out


def main(quick=False):
    d = bm.Design()
    sol = d.build()
    shape = sol.val()
    bb = tight_bbox(shape)
    print("== model")
    print(f"valid={shape.isValid()} solids={len(sol.solids().vals())} volume={shape.Volume():.1f} mm3")
    print("bbox X %.2f..%.2f  Y %.2f..%.2f  Z %.2f..%.2f" %
          (bb[0], bb[3], bb[1], bb[4], bb[2], bb[5]))
    export(sol)
    print("== outlets")
    faces = d.outlet_faces()
    total = sum(v[2] for v in faces.values())
    for k, v in faces.items():
        print(f"  {k:11s} X {v[0]:.2f}..{v[1]:.2f}  area {v[2]:.1f} mm2")
    mouth = d.mouth["area"]
    print(f"  total {total:.1f} mm2 = {100 * total / mouth:.0f} % of the fan mouth ({mouth:.0f} mm2)")
    print(f"  outlet inner bottom Z {d.z_floor_in:.2f}, nozzle tip Z {d.tip_z:.4f}, "
          f"margin {d.z_floor_in - d.tip_z:.2f} mm; outer floor Z {d.p.floor_out_z:.2f}")
    print(f"  face elevation {d.elev_deg:.1f} deg below horizontal")
    for k, (x, z) in d.aim_points().items():
        print(f"  jet of {k:11s} crosses the nozzle plane Y={d.ny:.2f} at X {x:.1f}, Z {z:.1f} "
              f"({d.tip_z - z:+.1f} mm vs tip, nozzle X {d.nx:.1f})")
    ov = overhang_report(EXPORT / f"{NAME}_print.stl")
    print("== printability (print orientation = assembly orientation, bed face Z=0)")
    print(f"  bed contact face {ov['bed_area']:.0f} mm2; faces steeper than 45 deg: {ov['area']:.0f} mm2 "
          f"({ov['flat_area']:.0f} flat ceilings in {ov['patches']} patches, longest bridge span "
          f"{ov['max_bridge']:.1f} mm; rest {ov['steep_area']:.0f} mm2 are pin / pocket round tops)")
    if quick:
        return 0

    import stock_toolhead as st
    import checks
    import render_views
    parts = st.load_parts()
    res = checks.run(shape.wrapped, parts)
    print("== clearances (exact, mm)")
    key = lambda kv: kv[1][0]
    for k, (dist, name) in sorted(res["min_distance"].items(), key=key)[:12]:
        tag = "hot" if k in checks.HOT else ("probe" if k == checks.PROBE else "")
        print(f"  {k:7s} {name[:34]:34s} {dist:7.3f} {tag}")
    hot = min(res["min_distance"][k][0] for k in checks.HOT)
    print(f"  min distance to heater block/sock/heater/thermistor: {hot:.3f}")
    print(f"  min distance to probe: {res['min_distance'][checks.PROBE][0]:.3f}")
    print("== overlap volume with kept stock parts (mm3)")
    for k, (v, name) in res["intersections"].items():
        note = "  (M2.5 screw thread engagement in the pilot hole, intended)" if k in checks.FAN_SCREWS else ""
        print(f"  {k} {name[:30]} {v:.4f}{note}")
    blk = checks.window_blockage(shape.wrapped, d.ref)
    print("== air windows (volume of the part inside, mm3)")
    for k, v in blk.items():
        print(f"  {k:17s} {v:.3f}")
    env = checks.envelope_violations(bb, d.ref)
    print("== envelope violations:", env if env else "none")
    bad = checks.summarize(res)
    bad += [(k, "air window", v, 0.0) for k, v in blk.items() if v > 1e-3]
    bad += [("envelope", n, v, lim) for n, v, lim in env]
    print("== violations:", bad if bad else "none")

    DOCS.mkdir(exist_ok=True)
    render_views.render_part(shape.wrapped, str(DOCS / "part_views.png"))
    render_views.render_assembly(shape.wrapped, parts, str(DOCS / "assembly_views.png"),
                                 nozzle_tip=(d.nx, d.ny, d.tip_z))
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main("--quick" in sys.argv))
