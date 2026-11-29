# SV08 5020 blower mount (replacement part cooling shroud)

## Purpose

A 3D printable replacement for the stock SV08 part cooling shroud. It holds the stock 5020 blower
at its stock pose, snaps onto the toolhead with four 4 x 3 mm magnets and blows air from the front
left, front and front right onto the nozzle. It is a single part, generated with CadQuery, exported
as STEP and STL.

## Assumptions

- The original shroud (air duct 5020, air deflector cover plate 3) is removed. The shroud itself is not in the STEP, only its magnets, so the interface was measured from the toolhead side.
- The stock 5020 blower, the 8 magnets (4 stay on the toolhead, 4 move to the new part), the hotend, the sock, the proximity probe and the M2.5 x 8 fan screws are kept.
- Toolboard, mainboard and wiring change. This part does not mount any electronics.
- Material: ABS or ASA, minimal supports (none needed).
- The 3010 fan and air deflector 2 at the rear are part of the carriage and stay in place. If you do not have them, nothing changes.
- Coordinates are the STEP assembly frame of `JXHSV08-06000 hotend assembly planetary.step`: Z up, -Y is the toolhead front, +Y the carriage.

## Measured reference dimensions

All values come from `reference/toolhead_reference.json` (written by `extract_reference.py`).

| Item | Value |
| --- | --- |
| Magnet | 4.0 mm diameter x 3.0 mm, axis along Y |
| Shroud-side magnet centres (X, Z) | (-364.27, -194.42), (-308.77, -194.42), (-364.77, -140.67), (-308.27, -140.67) |
| Install plate front face | Y 242.2747 (toolhead magnets flush, in 4.0 mm pockets 3.0 mm deep) |
| Toolhead magnet rings (from STEP) | inner radius 3.0 mm, outer 4.0 mm, 2 mm proud of the plate face |
| 5020 blower | X -364.48..-314.07, Y 194.67..214.67, Z -208.66..-156.99 |
| Blower intake | face Y 194.67, 34 mm bell mouth, centre X -336.47, Z -185.16 |
| Blower mouth | 43.55 x 18.09 mm = 788 mm2, plane Z -208.66, blows down |
| Fan ear holes | radius 2.20 / 2.15 mm, axes at (-360.96, -166.82) and (-317.12, -204.97) |
| Stock screws | M2.5 x 8, heads behind the fan (+Y), tips at Y 206.87 and 207.87 |
| Nozzle tip | X -335.70, Y 225.05, Z -224.07 |
| Sock | X -342.65..-328.11, Y 218.80..231.30 |
| Thermistor | X -359.94..-331.60, Y 223.75..229.45 |
| Probe | X -358.52..-346.52, Y 229.27..243.52, Z -222.17..-174.78 |
| 2515 fan intake face | X -313.70, 25 x 25 mm (Y 215.05..240.05, Z -190.07..-165.07), kept open |
| Stock shroud envelope | X -366.77..-306.27, Y 193.95..242.37, Z -220.75..-138.67 |

## Design

- Four posts (radius 2.8 mm) plug into the toolhead magnet rings (inner radius 3.0 mm). Each post seats on the plate face (Y 242.2747) and has a 4.2 mm x 3.1 mm pocket coaxial with the stock shroud-side magnet. The top left post is flattened because the gear case is 1.95 mm from that magnet.
- Two vertical rails stand in front of the 2515 fan so its intake window and the heatsink exhaust stay open. Bars along Y with 45 degree gussets carry the posts.
- The blower rests on a 1.2 mm deck (Z -208.66) and is located by lips left and right. A plate in front of it has a 36 mm teardrop window (45 degree roof) and two 3.8 mm pins through the fan ear holes with 2.0 mm pilot holes, 7 mm deep. The stock M2.5 screws thread into the pins from behind (4.6 to 5.6 mm engagement).
- The plenum under the mouth ends in three open inclined faces (36 degrees from vertical): a centre face and two wings yawed 45 degrees toward the nozzle. The outer strips are closed. Outlet areas: centre 309 mm2, each wing 79 mm2, total 468 mm2 (59 % of the mouth). The outlet floor is 3.17 mm above the tip, the part bottom 1.57 mm above the tip.
- Jet axes pass within 1.4 mm (wings) and 0.3 mm (centre) of the aim point, 2.5 mm below the tip at the nozzle axis.

## Measured clearances (exact)

| To | Distance |
| --- | --- |
| Heater block, sock, ceramic heater, thermistor | 4.005 mm (rule: 4 mm) |
| Probe | 2.96 mm |
| Screw heads of the toolhead (M3) | 1.50 and 1.74 mm |
| Gear case | 1.87 mm |
| Toolhead magnets | 0.21 mm gap (intended) |
| Install plate, blower | contact, no overlap (0.000 mm3) |
| Stock fan screws | 10.2 and 8.4 mm3 overlap = thread engagement in the pilot holes |

Wall thickness is at least 1.2 mm everywhere except the two features fixed by stock parts: the post sleeves (0.70 mm, the ring leaves 3.0 - 0.2 - 2.1) and the pins (0.9 mm around the pilot). The stock fan screw heads sit 1.44 mm above the deck on the fan itself, which is fixed by the blower.

Part: 66.3 x 51.2 x 84.6 mm, volume 27.15 cm3 (about 28.5 g in ABS), single valid solid.

## Hardware

- 4 x magnet 4 x 3 mm, reuse the four from the old shroud. Fit each so it attracts its toolhead magnet (check polarity before gluing). Glue them with CA or epoxy, pockets open toward the toolhead.
- 2 x M2.5 x 8 stock screws (the fan screws).

Assembly order: put the blower on the pins from behind, drive the two screws, glue the magnets, snap the part onto the toolhead. The screws are not reachable once mounted.

## Print settings (ABS)

- Enclosure, bed 100 to 110 C, nozzle 245 to 255 C, part cooling off or minimal, draft shield recommended.
- 0.2 mm layers, 4 walls, 30 to 40 % infill, brim 5 to 8 mm.
- Orientation: as modelled (Z up, flat bottom on the bed, `export/sv08_5020_blower_mount_print.stl`). No supports. Largest bridge is 4.2 mm, round pin and pocket tops print as small horizontal arcs.
- ABS shrinks about 0.5 to 0.8 %. Parameters to tune in `blower_mount.py` (`Params`): `pocket_d` 4.2 and `pocket_depth` 3.1 (magnet fit), `post_r` 2.8 (fit in the ring), `pin_d` 3.8 and `pin_pilot_d` 2.0 (screw bite), `fan_gap`, `seal_clearance`.

## Files

- `blower_mount.py` parametric model, `build.py` build and checks, `checks.py` exact clearance functions.
- `export/` STEP, print STL, STL in assembly coordinates. `docs/` preview images.

## Regenerate and test

```
export LD_LIBRARY_PATH=/projects/sandbox/.libs/rpm/usr/lib64 MPLCONFIGDIR=/tmp/mpl   # libGL for OCP in this sandbox
cd SV08/blower_mount
python build.py            # about 80 s, rewrites export/ and docs/
python -m pytest -v tests/ # 37 tests, none skipped
```
