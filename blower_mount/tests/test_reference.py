"""Checks that reference/toolhead_reference.json is reproduced from the STEP and is physically sane."""
import json
import math
from pathlib import Path

import pytest
from OCP.BRepExtrema import BRepExtrema_DistShapeShape

import extract_reference as er
import stock_toolhead as st

JSON_PATH = Path(__file__).resolve().parent.parent / "reference" / "toolhead_reference.json"
TOL = 0.01


@pytest.fixture(scope="session")
def ref():
    return json.loads(JSON_PATH.read_text())


@pytest.fixture(scope="session")
def fresh(parts):
    return json.loads(json.dumps(er.measure(parts)))


def compare(a, b, path=""):
    if isinstance(a, dict):
        assert isinstance(b, dict) and a.keys() == b.keys(), f"keys differ at {path}"
        for k in a:
            compare(a[k], b[k], f"{path}/{k}")
    elif isinstance(a, list):
        assert isinstance(b, list) and len(a) == len(b), f"length differs at {path}"
        for i, (x, y) in enumerate(zip(a, b)):
            compare(x, y, f"{path}[{i}]")
    elif isinstance(a, bool) or a is None or isinstance(a, str):
        assert a == b, f"{path}: {a!r} != {b!r}"
    else:
        assert abs(a - b) <= TOL, f"{path}: {a} vs {b}"


def test_json_reproduced_from_step(ref, fresh):
    compare(ref, fresh)


def test_part_counts_and_classification(parts):
    removed, kept = st.classify(parts)
    assert len(parts) == 90
    assert len(removed) == 9
    assert len(kept) == 81
    assert sum(st.is_shroud_magnet(p) for p in parts) == 4
    assert sum(st.is_toolhead_magnet(p) for p in parts) == 4
    names = {p.key for p in removed if not st.is_shroud_magnet(p)}
    assert names == {"NAUO8", "NAUO9", "NAUO87", "NAUO88", "NAUO89"}


def test_magnets_coaxial_and_dimensions(ref):
    sh = [m for m in ref["magnets"] if m["set"] == "shroud"]
    th = [m for m in ref["magnets"] if m["set"] == "toolhead"]
    assert len(sh) == 4 and len(th) == 4
    for m in sh + th:
        assert m["diameter"] == pytest.approx(4.0, abs=TOL)
        assert m["y_max"] - m["y_min"] == pytest.approx(3.0, abs=TOL)
    for m in sh:
        d = min(math.hypot(m["center_x"] - t["center_x"], m["center_z"] - t["center_z"]) for t in th)
        assert d < 0.6
        # shroud magnet lies in front of (lower Y than) the toolhead magnet, touching it
        t = min(th, key=lambda t: math.hypot(m["center_x"] - t["center_x"], m["center_z"] - t["center_z"]))
        assert 0 <= m["y_max"] - t["y_min"] < 0.2


def test_pockets_match_toolhead_magnets(ref):
    pk = ref["mating"]["toolhead_magnet_pockets_in_install_plate"]
    th = [m for m in ref["magnets"] if m["set"] == "toolhead"]
    assert len(pk) == 4
    for t in th:
        q = min(pk, key=lambda q: math.hypot(q["center_x"] - t["center_x"], q["center_z"] - t["center_z"]))
        assert math.hypot(q["center_x"] - t["center_x"], q["center_z"] - t["center_z"]) < 0.05
        assert q["radius"] == pytest.approx(2.0, abs=TOL)
        assert q["y_front"] == pytest.approx(ref["mating"]["plate_front_face_y"], abs=TOL)
    assert ref["mating"]["pocket_depth"] == pytest.approx(3.0, abs=TOL)
    assert ref["mating"]["magnet_front_flush_with_plate_face"] is True


def test_nozzle_tip_is_lowest_of_hotend_stack(ref):
    tip = ref["nozzle"]["tip_z"]
    lows = ref["hotend_stack_lowest_z"]
    assert min(lows.values()) == pytest.approx(tip, abs=TOL)
    others = [v for k, v in lows.items() if k != ref["nozzle"]["heating_block_key"]]
    assert all(v > tip + 1.0 for v in others)
    hb = ref["nozzle"]["heating_block_bbox"]
    assert hb["min"][2] == pytest.approx(tip, abs=TOL)
    x, y = ref["nozzle"]["tip_xy"]
    assert hb["min"][0] < x < hb["max"][0] and hb["min"][1] < y < hb["max"][1]


def test_fan_screw_axes_pass_through_fan_body(ref, parts):
    fan = st.by_pn(parts, "06037")
    fb = ref["fan_5020"]["bbox"]
    holes = ref["fan_5020"]["mounting_holes_in_fan"]
    for s in ref["fan_5020"]["stock_screws"]:
        x, z = s["axis_point_xz"]
        assert fb["min"][0] < x < fb["max"][0] and fb["min"][2] < z < fb["max"][2]
        assert s["axis_direction"] == [0, 1, 0]
        # axis coincides with a hole axis of the fan housing within the CAD seam offset
        assert min(math.hypot(x - h["x"], z - h["z"]) for h in holes) < 0.2
        # the screw shaft lies inside the fan housing Y range and clears the hole wall
        assert fb["min"][1] < s["shaft_y"][0] and s["shaft_y"][1] <= fb["max"][1] + 1.01
        sp = st.by_key(parts, s["key"])
        d = BRepExtrema_DistShapeShape(sp.shape, fan.shape)
        d.Perform()
        assert d.Value() < 1.0   # shaft sits in the ear hole (hole radius minus shaft radius ~0.9)
        # head sits behind the fan
        assert s["head_y"][0] >= fb["max"][1] - 0.01


def test_outlet_mouth(ref):
    m = ref["fan_5020"]["outlet_mouth"]
    fb = ref["fan_5020"]["bbox"]
    assert m["bottom_open_at_center"] is True
    assert m["flow_direction"] == [0, 0, -1]
    assert m["plane_z"] == pytest.approx(fb["min"][2], abs=TOL)
    assert fb["min"][0] < m["x_range"][0] < m["x_range"][1] < fb["max"][0]
    assert fb["min"][1] < m["y_range"][0] < m["y_range"][1] < fb["max"][1]
    assert 40 < m["width_x"] < 48 and 16 < m["depth_y"] < 20


def test_fan_2515_geometry(ref):
    f = ref["fan_2515"]
    assert f["intake_face_x"] - f["face_toward_heatsink_x"] == pytest.approx(15.0, abs=TOL)
    assert f["face_rect_y"][1] - f["face_rect_y"][0] == pytest.approx(25.0, abs=TOL)
    assert f["face_rect_z"][1] - f["face_rect_z"][0] == pytest.approx(25.0, abs=TOL)
    assert f["heatsink_block_bbox"]["max"][0] == pytest.approx(f["face_toward_heatsink_x"], abs=TOL)


def test_envelopes_and_removed(ref):
    e = ref["stock_shroud_envelope"]
    assert e["min"][1] < ref["fan_5020"]["bbox"]["min"][1] + 1.0
    assert e["max"][1] == pytest.approx(ref["magnet_summary"]["shroud_set_y"][1], abs=TOL)
    assert len(ref["removed_parts"]) == 9
    assert len(ref["kept_parts"]) == 81
    assert not any("air duct 5020" in p["name"] for p in ref["kept_parts"])
    for k in ("heating_block", "silicone_sock", "ceramic_heater", "thermistor", "probe",
              "cooling_aluminum_block", "gear_case", "stepper_36", "mgn12_block",
              "air_deflector2_rear", "fan_3010_rear"):
        assert k in ref["envelopes"]
