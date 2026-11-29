"""Geometry validation of the 5020 blower mount against the stock SV08 toolhead.

Run `python build.py` first so that export/ is current (test_exports_are_current checks that).
Nothing here is skipped or relaxed: when a check fails, the design in blower_mount.py is fixed.
"""
import math
from pathlib import Path

import cadquery as cq
import numpy as np
import pytest
import trimesh
from OCP.BRepAdaptor import BRepAdaptor_Surface
from OCP.BRepAlgoAPI import BRepAlgoAPI_Common
from OCP.BRepCheck import BRepCheck_Analyzer
from OCP.BRepClass3d import BRepClass3d_SolidClassifier
from OCP.BRepExtrema import BRepExtrema_DistShapeShape
from OCP.GeomAbs import GeomAbs_Cylinder, GeomAbs_Plane
from OCP.gp import gp_Pnt
from OCP.STEPControl import STEPControl_Reader
from OCP.TopAbs import TopAbs_FACE, TopAbs_IN
from OCP.TopExp import TopExp_Explorer
from OCP.TopoDS import TopoDS
from OCP.Bnd import Bnd_Box
from OCP.BRepBndLib import BRepBndLib

import blower_mount as bm
import build
import checks
import stock_toolhead as st

ROOT = Path(__file__).resolve().parent.parent
EXPORT = ROOT / "export"
NAME = "sv08_5020_blower_mount"
NO_OVERLAP = 1e-3          # mm3


# ------------------------------------------------------------------ helpers
def bbox(shape):
    b = Bnd_Box()
    BRepBndLib.AddOptimal_s(shape, b, False, False)
    return b.Get()


def common_volume(a, b):
    c = BRepAlgoAPI_Common(a, b)
    assert c.IsDone()
    return checks.volume(c.Shape())


def cyl_y(cx, cz, r, y0, y1):
    return cq.Solid.makeCylinder(r, y1 - y0, cq.Vector(cx, y0, cz), cq.Vector(0, 1, 0)).wrapped


def faces(shape):
    exp = TopExp_Explorer(shape, TopAbs_FACE)
    while exp.More():
        yield TopoDS.Face_s(exp.Current())
        exp.Next()


def y_cylinders(shape, radius, tol=1e-3):
    """Cylindrical faces with the given radius and an axis parallel to Y: list of
    (x_axis, z_axis, y_min, y_max)."""
    out = []
    for f in faces(shape):
        s = BRepAdaptor_Surface(f)
        if s.GetType() != GeomAbs_Cylinder:
            continue
        cyl = s.Cylinder()
        if abs(cyl.Radius() - radius) > tol:
            continue
        d = cyl.Axis().Direction()
        if abs(abs(d.Y()) - 1.0) > 1e-6:
            continue
        loc = cyl.Axis().Location()
        bb = bbox(f)
        out.append((loc.X(), loc.Z(), bb[1], bb[4]))
    return out


def inside(shape, p):
    c = BRepClass3d_SolidClassifier(shape, gp_Pnt(*[float(v) for v in p]), 1e-6)
    return c.State() == TopAbs_IN


def read_step(path):
    rd = STEPControl_Reader()
    assert rd.ReadFile(str(path)) == 1
    rd.TransferRoots()
    return rd.OneShape()


# ------------------------------------------------------------------ fixtures
@pytest.fixture(scope="session")
def design():
    return bm.Design()


@pytest.fixture(scope="session")
def sol(design):
    return design.build()


@pytest.fixture(scope="session")
def shape(sol):
    return sol.val().wrapped


@pytest.fixture(scope="session")
def ref(design):
    return design.ref


@pytest.fixture(scope="session")
def step_shape():
    return read_step(EXPORT / f"{NAME}.step")


@pytest.fixture(scope="session")
def mesh_print():
    return trimesh.load(str(EXPORT / f"{NAME}_print.stl"))


@pytest.fixture(scope="session")
def mesh_asm():
    return trimesh.load(str(EXPORT / f"{NAME}_assembly_coords.stl"))


@pytest.fixture(scope="session")
def kept(parts):
    return st.classify(parts)[1]


@pytest.fixture(scope="session")
def clearance(shape, parts):
    return checks.run(shape, parts)


@pytest.fixture(scope="session")
def shroud_magnets(ref):
    return [m for m in ref["magnets"] if m["set"] == "shroud"]


# ------------------------------------------------------------------ (a) valid single solid
def test_part_is_single_valid_solid(sol, shape):
    assert len(sol.solids().vals()) == 1
    assert BRepCheck_Analyzer(shape).IsValid()
    assert sol.val().Volume() > 10000.0


def test_exports_are_current(shape, step_shape):
    """The STEP in export/ is the model built from the current code (build.py was run)."""
    assert BRepCheck_Analyzer(step_shape).IsValid()
    assert checks.volume(step_shape) == pytest.approx(checks.volume(shape), rel=1e-4)
    a, b = bbox(step_shape), bbox(shape)
    assert a == pytest.approx(b, abs=1e-3)


def test_step_is_single_valid_solid(step_shape):
    n = sum(1 for _ in _solids(step_shape))
    assert n == 1


def _solids(s):
    from OCP.TopAbs import TopAbs_SOLID
    exp = TopExp_Explorer(s, TopAbs_SOLID)
    while exp.More():
        yield exp.Current()
        exp.Next()


# ------------------------------------------------------------------ (b) STL meshes
@pytest.mark.parametrize("name", ["mesh_print", "mesh_asm"])
def test_stl_watertight_and_volume(name, request, shape):
    m = request.getfixturevalue(name)
    assert m.is_watertight
    assert m.is_winding_consistent
    assert m.volume > 0
    assert m.volume == pytest.approx(checks.volume(shape), rel=0.01)


def test_stl_frames(mesh_print, mesh_asm, shape):
    bb = bbox(shape)
    lo = np.array(bb[:3])
    hi = np.array(bb[3:])
    assert mesh_asm.bounds[0] == pytest.approx(lo, abs=0.05)
    assert mesh_asm.bounds[1] == pytest.approx(hi, abs=0.05)
    # print STL: same orientation, bed face at Z = 0 and X, Y at 0
    assert mesh_print.bounds[0] == pytest.approx([0, 0, 0], abs=1e-3)
    assert mesh_print.bounds[1] == pytest.approx(hi - lo, abs=0.05)


# ------------------------------------------------------------------ (c) no overlap
def test_no_overlap_with_any_kept_part(shape, kept):
    """Exact boolean intersection with every kept stock part (including the 5020 fan). The
    two stock fan screws are the intended exception, they are checked in the screw tests."""
    sb = bbox(shape)
    tested = 0
    for p in kept:
        if p.key in checks.FAN_SCREWS:
            continue
        if not checks._overlap_box(sb, p.bbox(), 0.0):
            continue
        tested += 1
        v = common_volume(shape, p.shape)
        assert v < NO_OVERLAP, f"{p.key} {p.english}: overlap {v} mm3"
    assert tested >= 5          # install plate, 4 magnets, fan, ... really were tested


# ------------------------------------------------------------------ (d) distances
def test_distance_to_hot_parts(clearance):
    for key in checks.HOT:
        d, name = clearance["min_distance"][key]
        assert d >= 4.0, f"{key} {name}: {d}"


def test_distance_to_other_parts(clearance):
    """>= 1.5 mm to every other kept part. Exceptions, each checked explicitly: install plate and
    toolhead magnets (registration interface), fan (rests on the deck), fan screws (in the pins)."""
    special = set(checks.MATING) | {checks.FAN_5020} | set(checks.FAN_SCREWS)
    for key, (d, name) in clearance["min_distance"].items():
        if key in special or key in checks.HOT:
            continue
        assert d >= 1.5, f"{key} {name}: {d}"
    assert clearance["min_distance"][checks.PROBE][0] >= 1.5


def test_registration_interface(clearance):
    """Posts seat on the install plate face (touching, no overlap), magnets leave a small gap."""
    inter = clearance["intersections"]
    d_plate = clearance["min_distance"]["NAUO5"][0]
    assert d_plate < 0.01
    assert inter.get("NAUO5", (0.0, ""))[0] < NO_OVERLAP
    for key in ("NAUO26", "NAUO27", "NAUO28", "NAUO29"):
        d = clearance["min_distance"][key][0]
        assert 0.1 <= d <= 0.3, f"{key}: toolhead magnet gap {d}"
        assert inter.get(key, (0.0, ""))[0] < NO_OVERLAP


def test_fan_seat(shape, design, clearance, parts):
    fan = st.by_key(parts, checks.FAN_5020)
    d, _ = clearance["min_distance"][checks.FAN_5020]
    assert d < 0.01                                   # rests on the deck
    assert common_volume(shape, fan.shape) < NO_OVERLAP
    # fan on the deck, not floating: lowest fan Z equals the deck top
    assert fan.bbox()[2] == pytest.approx(design.z_deck_top, abs=1e-3)
    # stock screw heads hang 1.44 mm off the fan back above the deck (fan geometry, fixed)
    head = cq.Solid.makeBox(100, 20, 400, cq.Vector(-400, 214.7, -300)).wrapped
    for key in checks.FAN_SCREWS:
        h = BRepAlgoAPI_Common(st.by_key(parts, key).shape, head).Shape()
        assert checks.distance(shape, h) >= 1.4
    # lips locate the fan with the seal clearance on both sides
    fb = design.fan["bbox"]
    for x in (fb["min"][0] - design.p.seal_clearance + 0.05, fb["max"][0] + design.p.seal_clearance - 0.05):
        assert not inside(shape, (x, 205.0, design.z_deck_top + 1.5))


# ------------------------------------------------------------------ (e) magnets
def test_post_faces_on_plate_plane(shape, ref, shroud_magnets):
    y_plate = ref["mating"]["plate_front_face_y"]
    assert y_plate == pytest.approx(242.2747, abs=1e-4)
    hits = []
    for f in faces(shape):
        s = BRepAdaptor_Surface(f)
        if s.GetType() != GeomAbs_Plane:
            continue
        n = s.Plane().Axis().Direction()
        bb = bbox(f)
        if abs(abs(n.Y()) - 1.0) < 1e-6 and abs(bb[1] - y_plate) <= 0.02 and abs(bb[4] - y_plate) <= 0.02:
            hits.append(f)
    assert len(hits) == 4
    for m in shroud_magnets:
        near = [f for f in hits
                if math.hypot((bbox(f)[0] + bbox(f)[3]) / 2 - m["center_x"],
                              (bbox(f)[2] + bbox(f)[5]) / 2 - m["center_z"]) < 1.5]
        assert len(near) == 1
    assert bbox(shape)[4] == pytest.approx(y_plate, abs=0.02)      # nothing is behind the plate face


def test_magnet_pockets(shape, design, shroud_magnets):
    p = design.p
    pockets = y_cylinders(shape, p.pocket_d / 2)
    assert len(pockets) == 4
    for m in shroud_magnets:
        near = [q for q in pockets if math.hypot(q[0] - m["center_x"], q[1] - m["center_z"]) < 0.05]
        assert len(near) == 1, f"no pocket coaxial with {m['key']}"
        _, _, y0, y1 = near[0]
        assert y1 - y0 == pytest.approx(p.pocket_depth, abs=0.02)
        # stock 4 x 3 magnet pose lies in the pocket void: no overlap with the part
        mag = cyl_y(m["center_x"], m["center_z"], m["diameter"] / 2, m["y_min"], m["y_max"])
        assert common_volume(shape, mag) < NO_OVERLAP
        # and the magnet is held: its front end stays inside the pocket, rear end reaches the post face
        assert y0 < m["y_min"] < y1 and m["y_max"] >= y1 - 0.01
        # pocket bottom closes the pocket (material right in front of the pocket floor)
        assert inside(shape, (m["center_x"], y0 - 0.3, m["center_z"]))
        assert not inside(shape, (m["center_x"], y0 + 0.3, m["center_z"]))


def test_posts_plug_into_toolhead_rings(shape, ref, shroud_magnets):
    """Post outer radius is below the ring inner radius 3.0 mm, so each post centres in its ring."""
    posts = y_cylinders(shape, 2.8)
    assert len(posts) == 4
    for m in shroud_magnets:
        assert any(math.hypot(q[0] - m["center_x"], q[1] - m["center_z"]) < 0.05 for q in posts)


# ------------------------------------------------------------------ (f) fan pins and screws
def _holes(ref):
    return [h for h in ref["fan_5020"]["mounting_holes_in_fan"] if h["y"][1] - h["y"][0] > 5.0]


def test_pilot_holes(shape, design, ref):
    p = design.p
    pilots = y_cylinders(shape, p.pin_pilot_d / 2)
    assert len(pilots) == 2
    screws = {s["key"]: s for s in ref["fan_5020"]["stock_screws"]}
    for h in _holes(ref):
        q = [q for q in pilots if math.hypot(q[0] - h["x"], q[1] - h["z"]) < 0.05]
        assert len(q) == 1, "pilot hole axis does not match the fan ear hole axis"
        assert q[0][3] - q[0][2] == pytest.approx(p.pin_pilot_len, abs=0.02)
    # stock screw axes: the CAD screws sit up to 0.25 mm off the CAD ear holes (loose in a 4.3 mm hole)
    for s in screws.values():
        sx, sz = s["axis_point_xz"]
        assert min(math.hypot(q[0] - sx, q[1] - sz) for q in pilots) < 0.3
    # pins follow the ear holes too
    pins = y_cylinders(shape, p.pin_d / 2)
    assert len(pins) == 2
    for h in _holes(ref):
        assert any(math.hypot(q[0] - h["x"], q[1] - h["z"]) < 0.05 for q in pins)


def test_pins_fit_fan_ear_holes(design, ref):
    for h in _holes(ref):
        assert design.p.pin_d / 2 < h["radius"] - 0.2


def test_stock_screws_engage_only_in_pilot_annulus(shape, design, ref, parts):
    p = design.p
    for s in ref["fan_5020"]["stock_screws"]:
        screw = st.by_key(parts, s["key"])
        com = BRepAlgoAPI_Common(shape, screw.shape).Shape()
        vol = checks.volume(com)
        assert vol > 1.0                                          # thread engagement exists
        bb = bbox(com)
        engaged = bb[4] - bb[1]
        assert engaged >= 4.0, f"{s['key']}: engagement {engaged} mm"
        assert bb[1] == pytest.approx(screw.bbox()[1], abs=0.02)  # starts at the screw tip
        assert bb[4] <= p.pin_end_y + 1e-3                        # nothing at the screw head
        # everything inside the annulus  pilot radius .. shaft radius + 0.3 around the pilot axis
        pil = min(y_cylinders(shape, p.pin_pilot_d / 2),
                  key=lambda q: math.hypot(q[0] - s["axis_point_xz"][0], q[1] - s["axis_point_xz"][1]))
        ring = cq.Solid.makeCylinder(s["shaft_radius"] + 0.3, 30, cq.Vector(pil[0], 190, pil[1]),
                                     cq.Vector(0, 1, 0)).cut(
            cq.Solid.makeCylinder(p.pin_pilot_d / 2, 30, cq.Vector(pil[0], 190, pil[1]),
                                  cq.Vector(0, 1, 0))).wrapped
        outside = BRepAlgoAPI_Common(com, ring).Shape()
        assert checks.volume(outside) == pytest.approx(vol, rel=1e-6), "screw engages outside the pilot annulus"


def test_fan_intake_disc_free(shape, design, ref):
    cx, cz = ref["fan_5020"]["intake_center_xz"]
    y = ref["fan_5020"]["intake_face_y"]
    disc = cyl_y(cx, cz, ref["fan_5020"]["intake_opening_diameter"] / 2, y - 5.0, y)
    assert common_volume(shape, disc) < NO_OVERLAP


def test_screw_heads_reachable(shape, ref):
    """A 2 mm hex key along each screw axis, from the head side, is not blocked by the part."""
    for s in ref["fan_5020"]["stock_screws"]:
        x, z = s["axis_point_xz"]
        key = cyl_y(x, z, 1.0, s["head_y"][1], 260.0)
        assert common_volume(shape, key) < NO_OVERLAP


# ------------------------------------------------------------------ (g) outlets
def test_lowest_point_above_nozzle_tip(shape, ref):
    assert bbox(shape)[2] >= ref["nozzle"]["tip_z"] + 1.5


def _jets(design):
    """(name, face centre, unit direction) of each outlet face, flow towards +Y and down."""
    p = design.p
    zc = 0.5 * (design.z_ceil + design.z_floor_in)
    out = []
    for name, (a, b, _) in design.outlet_faces().items():
        xc = 0.5 * (a + b)
        k = {"left_wing": p.wing_k_left, "right_wing": -p.wing_k_right}.get(name, 0.0)
        d = np.array([k, 1.0, -design.t])
        out.append((name, np.array([xc, design.ys(xc, zc), zc]), d / np.linalg.norm(d)))
    return out


def test_outlets_open_on_both_sides_of_nozzle(shape, design):
    jets = _jets(design)
    xs = [c[0] for _, c, _ in jets]
    assert len(jets) >= 2
    assert min(xs) < design.nx < max(xs)
    for name, c, d in jets:
        assert not inside(shape, c - 0.5 * d), f"{name}: duct interior blocked"
        assert not inside(shape, c + 0.5 * d), f"{name}: outlet face blocked"
        # the opening is bounded by the floor below the face
        zf = design.z_floor_in - 0.8
        assert inside(shape, (c[0], design.ys(c[0], zf) - 0.5, zf))


def test_jets_pass_through_aim_point_and_are_unobstructed(shape, design):
    aim = np.array([design.nx, design.ny, design.tip_z - design.p.aim_below_tip])
    for name, c, d in _jets(design):
        v = aim - c
        dist = np.linalg.norm(v - d * v.dot(d))
        assert dist <= 4.0, f"{name}: jet axis misses the aim point by {dist:.1f} mm"
        assert v.dot(d) > 0                       # aim point lies downstream
        for s in np.arange(0.0, v.dot(d), 0.5):
            assert not inside(shape, c + s * d), f"{name}: jet blocked after {s} mm"


def test_duct_connects_fan_mouth_to_outlets(shape, design):
    m = design.mouth
    xc = 0.5 * sum(m["x_range"])
    yc = 0.5 * sum(m["y_range"])
    # straight down through the opening in the deck into the plenum
    for z in np.arange(design.z_ceil - 0.5, design.z_floor_in + 0.5, -0.5):
        assert not inside(shape, (xc, yc, z))
    # the opening in the deck covers the mouth
    for x in (m["x_range"][0] + 0.2, m["x_range"][1] - 0.2):
        assert not inside(shape, (x, yc, design.z_ceil + 0.3))
    # outlet area is a substantial share of the fan mouth
    total = sum(v[2] for v in design.outlet_faces().values())
    assert total >= 0.5 * m["area"]


# ------------------------------------------------------------------ (h) 2515 intake window
def test_2515_intake_window_open(shape, ref):
    f = ref["fan_2515"]
    x = f["intake_face_x"]
    y0, y1 = f["face_rect_y"]
    z0, z1 = f["face_rect_z"]
    assert (y1 - y0, z1 - z0) == pytest.approx((25.0, 25.0), abs=0.01)
    box = cq.Solid.makeBox(10.0, y1 - y0, z1 - z0, cq.Vector(x, y0, z0)).wrapped
    assert common_volume(shape, box) < NO_OVERLAP


def test_heatsink_exhaust_window_open(shape, ref):
    for name, v in checks.window_blockage(shape, ref).items():
        assert v < NO_OVERLAP, name


# ------------------------------------------------------------------ (i) envelope
def test_bbox_within_envelope(shape, ref):
    assert checks.envelope_violations(bbox(shape), ref) == []


# ------------------------------------------------------------------ (j) wall thickness
def _thickness(m, idx):
    """Wall thickness at face centres: distance along the inward normal to the opposite face.
    Only hits on a face that is (nearly) antiparallel count as a wall. A ray that ends on a
    face at a steep angle runs into a wedge (sharp edge), which is not a wall thickness."""
    c = m.triangles_center[idx]
    n = m.face_normals[idx]
    org = c - n * 1e-3
    loc, ray, tri = m.ray.intersects_location(org, -n, multiple_hits=False)
    t = np.full(len(idx), np.inf)
    opposed = (m.face_normals[tri] * n[ray]).sum(axis=1) < -0.9
    t[ray[opposed]] = np.linalg.norm(loc[opposed] - c[ray[opposed]], axis=1)
    return t


def _axis_dist(c, cx, cz):
    return np.hypot(c[:, 0] - cx, c[:, 2] - cz)


def test_wall_thickness(mesh_asm, shroud_magnets, ref):
    """Every wall is >= 1.2 mm except the two interface features that the stock parts fix:
    the post sleeves around the magnets (ring inner radius 3.0 mm leaves 0.7 mm) and the pins in
    the 4.3 mm fan ear holes around the M2.5 pilot (0.9 mm). Those two are bounded explicitly."""
    m = mesh_asm
    c = m.triangles_center
    holes = _holes(ref)
    in_post = np.zeros(len(c), bool)
    for q in shroud_magnets:
        in_post |= (_axis_dist(c, q["center_x"], q["center_z"]) < 3.0) & (c[:, 1] > 233.0)
    in_pin = np.zeros(len(c), bool)
    for h in holes:
        in_pin |= (_axis_dist(c, h["x"], h["z"]) < 2.0) & (c[:, 1] > 205.0) & (c[:, 1] < 213.0)
    rng = np.random.default_rng(1)
    free = np.where(~in_post & ~in_pin)[0]
    idx = free if len(free) <= 6000 else rng.choice(free, 6000, replace=False, p=m.area_faces[free] / m.area_faces[free].sum())
    t = _thickness(m, idx)
    assert t.min() >= 1.2 - 0.01, f"thin wall {t.min():.3f} mm at {c[idx[t.argmin()]]}"
    sleeve = np.where(in_post)[0]
    assert _thickness(m, sleeve).min() >= 0.65
    pins = np.where(in_pin)[0]
    assert _thickness(m, pins).min() >= 0.85


# ------------------------------------------------------------------ (k) overhangs
def test_overhangs(mesh_print):
    m = mesh_print
    n, c, a = m.face_normals, m.triangles_center, m.area_faces
    over = (n[:, 2] < -math.cos(math.radians(45.0)) - 1e-4) & (c[:, 2] > 0.05)
    flat = over & (n[:, 2] < -0.999)
    steep = over & ~flat
    rep = build.overhang_report(EXPORT / f"{NAME}_print.stl")
    assert rep["flat_area"] == pytest.approx(float(a[flat].sum()), rel=1e-6)
    assert rep["max_bridge"] <= 15.0, f"bridge span {rep['max_bridge']:.1f} mm"
    # the rest is the round top of horizontal pins and pockets (diameter <= 4.3 mm)
    import scipy.sparse as sp
    from scipy.sparse.csgraph import connected_components
    idx = np.where(steep)[0]
    assert len(idx) > 0
    adj = m.face_adjacency
    e = adj[np.isin(adj, idx).all(axis=1)]
    g = sp.coo_matrix((np.ones(len(e)), (e[:, 0], e[:, 1])), shape=(len(n), len(n)))
    _, lab = connected_components(g, directed=False)
    for L in np.unique(lab[idx]):
        f = idx[lab[idx] == L]
        pts = m.triangles[f].reshape(-1, 3)
        assert np.ptp(pts[:, 0]) <= 4.4, f"steep overhang patch {np.ptp(pts[:, 0]):.1f} mm wide near {c[f].mean(0)}"
        assert abs(n[f, 1]).max() < 0.35        # axis of the round top runs along Y
    # the bed face is the single largest flat face at Z = 0
    assert rep["bed_area"] > 500.0
