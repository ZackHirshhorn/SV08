"""Parametric CadQuery model of a 3D-printable 5020 blower mount / part cooling
shroud for the Sovol SV08 toolhead (material: ABS).

Frame: STEP assembly coordinates of the stock toolhead (mm). Z is up (nozzle at
the bottom), -Y is the front of the toolhead (5020 fan side) and +Y is the back
(carriage side). All measured numbers are read from
reference/toolhead_reference.json (written by extract_reference.py), nothing
measured is hard coded here. Only design choices live in Params.

Concept (see README for the long version)
-----------------------------------------
* Four magnet posts plug into the C-shaped rings that surround the four
  toolhead magnets (ring inner radius 3.0 mm). Each post carries a 4.2 x 3.1 mm
  pocket for a 4 x 3 mm magnet, coaxial with the stock shroud-side magnet.
* Two side rails (one left, one right) and two bars along Y link the posts to a
  front plate / plenum that sits in front of the stock 5020 blower, which stays
  at its stock pose.
* The plate has two pins that pass through the blower ear holes (same holes the
  stock M2.5x8 screws use). The stock screws thread into the pins from behind.
* The plenum under the blower mouth is sealed against the fan and ends in
  inclined open faces (the outlets) that blow down onto the nozzle from the
  front-left, front and front-right.
"""
from __future__ import annotations

import json
import math
from dataclasses import dataclass, field
from pathlib import Path

import cadquery as cq

HERE = Path(__file__).resolve().parent
REF_PATH = HERE / "reference" / "toolhead_reference.json"


def load_reference(path=REF_PATH):
    with open(path) as f:
        return json.load(f)


@dataclass
class Params:
    """Design parameters. Measured values are NOT here, they come from the JSON."""
    # ---- general (ABS) -------------------------------------------------
    wall: float = 1.6                 # duct wall, 4 perimeters of 0.4 mm
    roof: float = 1.2                 # plenum deck under the fan (limited by the sock clearance)
    # ---- magnet interface ----------------------------------------------
    magnet_d: float = 4.0
    magnet_len: float = 3.0
    pocket_d: float = 4.2             # press fit / glue, ABS shrinks holes a little
    pocket_depth: float = 3.1         # magnet ends 0.1 mm below the post face
    post_r: float = 2.80              # ring inner radius is 3.0 mm
    post_gap: float = 0.05            # post face stops this far in front of the plate face
    post_flat_tl: float = 1.9         # top-left post is cut flat at +X (gear case is 1.95 mm from the magnet)
    post_y0: float = 233.4            # posts start inside the rail / web
    # ---- frame: rails, bars, gussets -----------------------------------
    # The two vertical rails stand in FRONT of the 2515 fan (Y 215.05..240.05) so the open
    # windows on both X sides of the 2515 fan and its heatsink stay free. Four short bars
    # along Y carry the magnet posts from the rails.
    rail_y: tuple = (207.0, 213.5)
    rail_l_x: tuple = (-369.7, -366.7)    # envelope limit X -369.77, gear case starts at X -365.2
    rail_r_x: tuple = (-309.3, -303.4)    # envelope limit X -303.27
    bar_half_h: float = 2.8               # bars are as tall as the posts
    pad_y0: float = 232.4                 # pad (bar widens to the post) Y range start
    bar_end_y: float = 236.4              # bars / pads end here; the 45 deg gussets then stay out of the 2515 intake window
    bed_bar_l_x: tuple = (-369.7, -364.8)
    bed_bar_r_x: tuple = (-312.6, -304.2)
    bed_bar_z: tuple = (-222.5, -208.66)  # lies on the bed, ties the rails to the plate
    # ---- front plate / fan retention ---------------------------------
    plate_x: tuple = (-366.0, -311.0)
    plate_y0: float = 191.1               # envelope: stock front 193.95 - 3 mm = 190.95
    plate_z_top: float = -155.5
    fan_gap: float = 0.2                  # plate back face to fan intake face
    window_d: float = 36.0                # fan intake opening (fan bell mouth is 34 mm)
    pin_d: float = 3.8                    # through the 4.3..4.4 mm fan ear holes
    pin_pilot_d: float = 2.0              # M2.5 thread forming pilot in ABS
    pin_pilot_len: float = 7.0
    pin_end_y: float = 212.5              # pin tip. stock screws reach Y 206.9..207.9 from behind
    cable_slot_w: float = 6.0
    cable_slot_h: float = 3.0
    cable_slot_x: float = -361.0          # centre of the cable slot in the plate top edge
    # ---- plenum / duct -------------------------------------------------
    floor_out_z: float = -222.5           # outer floor (nozzle tip -224.07 + 1.5 mm)
    inner_x: tuple = (-363.0, -315.4)
    outer_x: tuple = (-364.6, -313.8)
    seal_clearance: float = 0.3           # opening around the measured mouth rectangle
    mouth_back_trim: float = 0.2          # the deck back lip needs this much room (sock clearance)
    lip_h: float = 3.0                    # fan locating lip (left and front sides)
    lip_t: float = 1.2
    sock_clear: float = 4.0
    outlet_y_sock_edge: float = 214.8     # outlet faces stay in front of sock Y min 218.8 - 4.0
    aim_below_tip: float = 2.5            # jets cross the nozzle axis this far below the tip
    # sock / heater footprint in X (sock X -342.65..-328.11) +- 4 mm
    centre_x: tuple = (-346.65, -324.1)
    wing_k_left: float = 0.45             # yaw slope of the left wing face (dY per dX)
    wing_k_right: float = 0.45
    wing_left_len: float = 11.35          # X length of the left wing (ends at X -358.0, thermistor starts at -359.9)
    wing_right_len: float = 8.7           # ends at the inner wall
    relief_x: tuple = (-320.6, -312.0)    # relief under the right screw head (NAUO79)
    relief_y: tuple = (205.5, 219.5)
    relief_depth: float = 0.7


def _box(x0, x1, y0, y1, z0, z1):
    return cq.Workplane("XY").add(
        cq.Solid.makeBox(x1 - x0, y1 - y0, z1 - z0, cq.Vector(x0, y0, z0)))


def _cyl_y(cx, cz, r, y0, y1):
    return cq.Workplane("XY").add(
        cq.Solid.makeCylinder(r, y1 - y0, cq.Vector(cx, y0, cz), cq.Vector(0, 1, 0)))


def _hexa(xa, xb, za, zb, yf, ysfun, shift=0.0):
    """Solid between the plane Y=yf and the surface y=ysfun(x,z)+shift over the
    rectangle [xa,xb] x [za,zb]. ysfun must be linear on the rectangle so all side
    faces are planar (ruled loft between two quads)."""
    f = [cq.Vector(xa, yf, za), cq.Vector(xb, yf, za), cq.Vector(xb, yf, zb), cq.Vector(xa, yf, zb)]
    b = [cq.Vector(x, ysfun(x, z) + shift, z) for x, z in ((xa, za), (xb, za), (xb, zb), (xa, zb))]
    wf = cq.Wire.makePolygon(f + [f[0]])
    wb = cq.Wire.makePolygon(b + [b[0]])
    return cq.Workplane("XY").add(cq.Solid.makeLoft([wf, wb], True))


class Design:
    """Computes the derived geometry (outlet surface, aim, areas) and builds the solid."""

    def __init__(self, p: Params | None = None, ref: dict | None = None):
        self.p = p or Params()
        self.ref = ref or load_reference()
        r, p = self.ref, self.p
        self.y_mate = r["mating"]["plate_front_face_y"]
        self.mag = [m for m in r["magnets"] if m["set"] == "shroud"]
        self.fan = r["fan_5020"]
        self.nozzle = r["nozzle"]
        self.tip_z = self.nozzle["tip_z"]
        self.nx, self.ny = self.nozzle["tip_xy"]
        self.mouth = self.fan["outlet_mouth"]
        self.fan_y0 = self.fan["bbox"]["min"][1]
        self.fan_z0 = self.fan["bbox"]["min"][2]
        # vertical layout of the plenum
        self.z_floor_in = p.floor_out_z + p.wall
        self.z_deck_top = self.mouth["plane_z"]            # fan seat
        self.z_ceil = self.z_deck_top - p.roof
        self.v = self.z_ceil - self.z_floor_in             # inner height
        self.y_front_in = self.fan_y0 - p.fan_gap          # plate back face
        self.solve_outlet()

    # ---- outlet surface ------------------------------------------------
    def solve_outlet(self):
        """Centre face plane: y = y_top + t (z - z_ceil), t = tan(elevation).
        t is chosen so the jet from the centre of the centre face crosses the
        nozzle axis aim_below_tip under the tip."""
        p = self.p
        zc = 0.5 * (self.z_ceil + self.z_floor_in)
        aim_z = self.tip_z - p.aim_below_tip
        # top edge Y so that the deck back lip (at the roof top) stays at the sock edge
        # y(z_deck_top) = y_top + t*roof = outlet_y_sock_edge
        # centre of face: y_c = y_top - t*v/2 ; need zc - t*(ny - y_c) = aim_z
        # => t*(ny - y_top + t*v/2) = zc - aim_z ; y_top = Ysock - t*roof
        dz = zc - aim_z
        a = self.v / 2 + p.roof
        b = self.ny - p.outlet_y_sock_edge
        # a t^2 + b t - dz = 0
        t = (-b + math.sqrt(b * b + 4 * a * dz)) / (2 * a)
        self.t = t
        self.y_top = p.outlet_y_sock_edge - t * p.roof     # face top edge Y (at z_ceil) in centre section
        self.elev_deg = math.degrees(math.atan(t))

    def ys(self, x, z):
        """Y of the outlet surface (centre section, wings add a yaw slope)."""
        p = self.p
        y = self.y_top + self.t * (z - self.z_ceil)
        xl, xr = p.centre_x
        if x < xl:
            y += p.wing_k_left * min(xl - x, p.wing_left_len)
        elif x > xr:
            y += p.wing_k_right * min(x - xr, p.wing_right_len)
        return y

    def segments(self):
        p = self.p
        xl, xr = p.centre_x
        xs = [p.outer_x[0], xl - p.wing_left_len, xl, xr, p.outer_x[1]]
        return list(zip(xs[:-1], xs[1:]))

    def outlet_faces(self):
        """Planar outlet faces as dict(name -> (x0, x1, area_mm2))."""
        p = self.p
        out = {}
        xl, xr = p.centre_x
        ix0, ix1 = p.inner_x
        segs = [("left_strip", ix0, xl - p.wing_left_len, 0.0),
                ("left_wing", xl - p.wing_left_len, xl, p.wing_k_left),
                ("centre", xl, xr, 0.0),
                ("right_wing", xr, ix1, p.wing_k_right)]
        for name, a, b, k in segs:
            area = (b - a) * self.v * math.sqrt(1 + self.t ** 2 + k ** 2)
            out[name] = (a, b, area)
        return out

    def aim_points(self):
        """Where the jet axis of each face crosses the nozzle axis plane Y=ny:
        returns dict(name -> (x_at_ny, z_at_ny))."""
        p = self.p
        res = {}
        zc = 0.5 * (self.z_ceil + self.z_floor_in)
        for name, (a, b, area) in self.outlet_faces().items():
            xc = 0.5 * (a + b)
            yc = self.ys(xc, zc)
            if name == "left_wing":
                k = p.wing_k_left
                dxdy, sx = k, +1
            elif name == "right_wing":
                k = p.wing_k_right
                dxdy, sx = k, -1
            else:
                dxdy, sx = 0.0, 0
            dy = self.ny - yc
            res[name] = (xc + sx * dxdy * dy, zc - self.t * dy)
        return res

    # ---- build ----------------------------------------------------------
    def build(self):
        p = self.p
        parts = [self._plenum(), self._plate(), self._frame()]
        s = parts[0]
        for q in parts[1:]:
            s = s.union(q)
        s = self._magnet_pockets(s)
        s = s.clean()
        return s

    def _plenum(self):
        p = self.p
        ox0, ox1 = p.outer_x
        ix0, ix1 = p.inner_x
        yf_out = self.fan_y0 - 3.0     # starts inside the plate
        z0, z1 = p.floor_out_z, self.z_deck_top
        outer = None
        for xa, xb in self.segments():
            h = _hexa(xa, xb, z0, z1, yf_out, self.ys)
            outer = h if outer is None else outer.union(h)
        # cavity: same surface shifted back by 1 mm so the faces open cleanly
        cav = None
        xl, xr = p.centre_x
        cut_x = [ix0, xl - p.wing_left_len, xl, xr, ix1]
        for xa, xb in zip(cut_x[:-1], cut_x[1:]):
            h = _hexa(xa, xb, self.z_floor_in, self.z_ceil, self.y_front_in, self.ys, shift=1.0)
            cav = h if cav is None else cav.union(h)
        # opening in the deck (fan mouth + clearance)
        m = self.mouth
        s = p.seal_clearance
        opening = _box(m["x_range"][0] - s, m["x_range"][1] + s,
                       m["y_range"][0] - s, m["y_range"][1] - p.mouth_back_trim,
                       self.z_ceil - 0.5, self.z_deck_top + 0.5)
        body = outer.cut(cav).cut(opening)
        # fan locating lips (left and front, no back lip so the fan slides in from behind)
        fx0, fx1 = self.fan["bbox"]["min"][0], self.fan["bbox"]["max"][0]
        c = p.seal_clearance
        zt = self.z_deck_top
        lipL = _box(fx0 - c - p.lip_t, fx0 - c, self.y_front_in, self.fan["bbox"]["max"][1] - 0.7, zt - 0.2, zt + p.lip_h)
        lipR = _box(fx1 + c, fx1 + c + p.lip_t, self.y_front_in, 205.0, zt - 0.2, zt + p.lip_h)
        body = body.union(lipL).union(lipR)
        # relief under the right fan screw head (distance >= 1.5 mm)
        relief = _box(p.relief_x[0], p.relief_x[1], p.relief_y[0], p.relief_y[1],
                      zt - p.relief_depth, zt + 3.0)
        # do not cut the lip and the fan seat on the front part
        body = body.cut(relief)
        return body

    def _plate(self):
        p = self.p
        fan = self.fan
        y1 = self.y_front_in
        plate = _box(p.plate_x[0], p.plate_x[1], p.plate_y0, y1, p.floor_out_z, p.plate_z_top)
        # teardrop window (45 degree roof so it prints without support)
        cx, cz = fan["intake_center_xz"]
        r = p.window_d / 2
        win = cq.Workplane("XZ", origin=(0, y1 + 1.0, 0)).center(cx, cz).circle(r).extrude(y1 - p.plate_y0 + 2.0)
        k = r / math.sqrt(2)
        tri = (cq.Workplane("XZ", origin=(0, y1 + 1.0, 0))
               .polyline([(cx - k, cz + k), (cx, cz + r * math.sqrt(2)), (cx + k, cz + k)]).close()
               .extrude(y1 - p.plate_y0 + 2.0))
        plate = plate.cut(win).cut(tri)
        # cable slot in the top edge
        sx = p.cable_slot_x
        slot = _box(sx - p.cable_slot_w / 2, sx + p.cable_slot_w / 2, p.plate_y0 - 1, y1 + 1,
                    p.plate_z_top - p.cable_slot_h, p.plate_z_top + 1)
        plate = plate.cut(slot)
        # pins through the fan ear holes, M2.5 pilot hole from the tip
        # pin axes = ear hole axes of the fan (the long hole sections). The stock screw axes
        # are up to 0.25 mm off the CAD holes, the pins follow the holes so the fan always fits.
        for hole in [h for h in fan["mounting_holes_in_fan"] if h["y"][1] - h["y"][0] > 5.0]:
            x, z = hole["x"], hole["z"]
            pin = _cyl_y(x, z, p.pin_d / 2, y1 - 0.5, p.pin_end_y)
            pilot = _cyl_y(x, z, p.pin_pilot_d / 2, p.pin_end_y - p.pin_pilot_len, p.pin_end_y + 0.1)
            plate = plate.union(pin).cut(pilot)
        return plate

    def _frame(self):
        """Rails, bed bars, magnet bars with 45 degree gussets, pads and posts."""
        p = self.p
        y_face = self.y_mate - p.post_gap
        zs = [m["center_z"] for m in self.mag]
        ztop = max(zs) + p.bar_half_h
        ry0, ry1 = p.rail_y
        y_end = p.bar_end_y
        f = None

        def add(a):
            nonlocal f
            f = a if f is None else f.union(a)

        # vertical rails
        add(_box(p.rail_l_x[0], p.rail_l_x[1], ry0, ry1, p.floor_out_z, ztop))
        add(_box(p.rail_r_x[0], p.rail_r_x[1], ry0, ry1, p.floor_out_z, ztop))
        # bed bars from the plate to the rails
        add(_box(p.bed_bar_l_x[0], p.bed_bar_l_x[1], p.plate_y0 + 1.0, ry1, p.bed_bar_z[0], p.bed_bar_z[1]))
        add(_box(p.bed_bar_r_x[0], p.bed_bar_r_x[1], p.plate_y0 + 1.0, ry1, p.bed_bar_z[0], p.bed_bar_z[1]))
        for m in self.mag:
            cx, cz = m["center_x"], m["center_z"]
            left = cx < -336.0
            rx = p.rail_l_x if left else p.rail_r_x
            zb, zt = cz - p.bar_half_h, cz + p.bar_half_h
            # bar along Y from the rail to the pad
            add(_box(rx[0], rx[1], ry1 - 0.5, y_end, zb, zt))
            # 45 degree gusset under the bar so it prints without support
            L = y_end - ry1
            gus = (cq.Workplane("YZ", origin=(rx[0], 0, 0))
                   .polyline([(ry1 - 0.5, zb), (y_end, zb), (ry1 - 0.5, zb - (L + 0.5))]).close()
                   .extrude(rx[1] - rx[0]))
            add(gus)
            # pad from the rail to the post
            xa, xb = (rx[0], cx) if left else (cx, rx[1])
            add(_box(xa, xb, p.pad_y0, y_end, zb, zt))
            post = _cyl_y(cx, cz, p.post_r, p.post_y0, y_face)
            if m["key"] == "NAUO25":      # top-left, gear case on the +X side
                cutter = _box(cx + p.post_flat_tl, cx + 10, p.post_y0 - 1, y_face + 1, cz - 10, cz + 10)
                post = post.cut(cutter)
            add(post)
        return f

    def _magnet_pockets(self, s):
        p = self.p
        y_face = self.y_mate - p.post_gap
        for m in self.mag:
            pocket = _cyl_y(m["center_x"], m["center_z"], p.pocket_d / 2,
                            y_face - p.pocket_depth + p.post_gap * 0, y_face + 0.5)
            s = s.cut(pocket)
        return s


def build(params: Params | None = None, ref: dict | None = None):
    """Return the finished cadquery Workplane (one solid) in STEP assembly coordinates."""
    return Design(params, ref).build()


if __name__ == "__main__":
    d = Design()
    sol = d.build()
    bb = sol.val().BoundingBox()
    print("valid", sol.val().isValid(), "solids", len(sol.solids().vals()),
          "vol", round(sol.val().Volume(), 1))
    print("bbox", [round(v, 2) for v in (bb.xmin, bb.ymin, bb.zmin, bb.xmax, bb.ymax, bb.zmax)])
    print("elev", round(d.elev_deg, 1), "faces", {k: round(v[2], 1) for k, v in d.outlet_faces().items()})
