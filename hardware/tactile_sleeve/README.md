# Slip-on tactile sensor sleeve (v1)

Software-only, parametric CAD for a TPU thimble that slips over the Aero Hand
Open fingertip link. The sleeve carries a disc magnet at the pad centre. A
magnetometer board (PLACEHOLDER, 8 x 8 x 1 mm) sits in a pocket under it on
the finger side, separated from the magnet by a 0.5 mm wall. The sleeve wall is
meant to be printed as gyroid with no top or bottom solid layers, so the
lattice itself is the contact surface.

**All values are first guesses to be tuned on a test print. No material
values were measured and no forces or numbers are invented.**

**v1 change:** the placeholder board pocket is smaller: the placeholder board
is 8 x 8 x 1.0 mm (was 10 x 10 x 1.0 mm), so the pocket is 8.4 x 8.4 x 1.2 mm
(was 10.4 x 10.4 x 1.2 mm). The pocket fits boards from about 6 to 8 mm wide.
The curved sleeve top now stays closed over the whole pocket. The magnet
pocket is unchanged (N52 disc, McMaster 5862K139). The board thickness, the
chip position and the wire exit are still **unknown**; 8 x 8 x 1.0 mm is only
a placeholder.

## Files
| File | What it is |
| --- | --- |
| `sleeve.py` | Parametric generator (STL + section figure + checks JSON) |
| `out/sleeve_v1_index_tip.stl` | Current (v1) sleeve mesh (mm, tip link STL axes, watertight) |
| `out/sleeve_v1_index_tip_section.png` | v1 section A-A (through the magnet/board axis), section B-B (lateral) and a 3D view |
| `out/sleeve_v1_index_tip_info.json` | Parameters, derived pocket sizes and fit checks of the v1 run |
| `out/sleeve_v0_index_tip.stl` | Previous (v0) sleeve mesh with the 10 x 10 mm board placeholder |
| `out/sleeve_v0_index_tip_section.png` | v0 section figure |
| `out/sleeve_v0_index_tip_info.json` | v0 checks JSON |
| `PRINT_NOTE.md` | Orientation, gyroid settings, nozzle and first slicer values |

## Input meshes
The three meshes are in `ros2/src/aero_hand_open_description/meshes/` and are
stored in **metres** (`sleeve.py` multiplies by 1000):

| Mesh | Extents (mm) |
| --- | --- |
| `right_index_tip_link.STL` (default base) | 13.86 x 12.14 x 19.49 |
| `right_middle_tip_link.STL` | 13.86 x 12.14 x 19.49 (same bounding box) |
| `right_index_distal_link.STL` | 14.04 x 14.69 x 30.58 (not used as base) |

The tip link is not a solid block: it is a thin open cap (shell) that mounts on
the distal link. The script therefore first solidifies it (closing with
`solidify_radius = 3.5 mm`), which fills its internal cavities and openings
without changing the outer surface. The sleeve then fits the outside of that
solid fingertip.

All coordinates are in the tip link STL frame (X lateral, Y depth, Z along the
finger; the pad faces -Y and the fingertip apex is at +Z).

## Run
```
pip install numpy scipy trimesh scikit-image matplotlib rtree shapely fast-simplification
python sleeve.py                          # default index tip sleeve (v1)
python sleeve.py --gap 0.25 --lip-press 0.5 --wall 2.0
python sleeve.py --board-w 6 --board-l 6 --board-t 1.0 --tag sleeve_v1_board6
python sleeve.py --board-w 6 --board-l 6 --board-t 1.0 --tag sleeve_v0_board6
python sleeve.py --tip ../../ros2/src/aero_hand_open_description/meshes/right_middle_tip_link.STL
```
`python sleeve.py --help` lists every parameter. A run takes about 30 s and
voxel pitch is 0.1 mm, so dimensions are good to about +/-0.05-0.1 mm.

## Parameters (defaults are first guesses)
| Parameter | Default | Meaning |
| --- | --- | --- |
| `gap` | 0.2 mm | clearance between fingertip and sleeve cavity |
| `wall` | 2.0 mm | sleeve wall thickness (slicer turns it into gyroid) |
| `lip_press` | 0.4 mm | inner opening at the base rim is smaller than the fingertip by this per side |
| `lip_height` | 2.5 mm | the lip tapers back to the normal gap over this height |
| `solidify_radius` | 3.5 mm | fills gaps up to 2x this in the open tip-link shell (modelling only) |
| `mag_dia`, `mag_len` | 4.7625, 1.5875 mm | 1/16 x 3/16 in N52 disc (5862K139): 3/16 in OD, 1/16 in thick |
| `mag_radial_clear` | 0.2 mm per side | pocket diameter = magnet diameter + 2 x clear = 5.16 mm |
| `mag_axial_clear` | 0.1 mm | free space under the magnet |
| `mag_recess` | 0.6 mm | magnet top face below the sleeve surface on the axis |
| `wall_under_mag` | 0.5 mm | sleeve material between magnet bottom and board pocket |
| `board_w`, `board_l`, `board_t` | 8, 8, 1.0 mm | PLACEHOLDER board size, not yet chosen (was 10, 10, 1.0 in v0) |
| `board_clear` | 0.2 mm | clearance on every board side -> pocket 8.4 x 8.4 x 1.2 mm |
| `pad_angle_deg` | 45 deg | pad axis: 0 = pad side (-Y), 90 = fingertip apex (+Z) |
| `pad_x` | 0 mm | lateral position of the pad axis |
| `pitch` | 0.1 mm | voxel size of the internal distance-field grid |

## How it is built
1. Voxelize the tip link STL (z-ray parity), solidify it (closing), compute a
   signed distance field.
2. Sleeve material = `gap <= distance <= gap + wall`, above the base plane.
3. Lip = extra material at the open end whose inner boundary reaches
   `lip_press` into the fingertip at the base rim and tapers back to `gap`.
4. Magnet pocket = cylinder of Ø5.16 mm, cut from outside down to
   `mag_recess + mag_len + mag_axial_clear = 2.29 mm` below the outer surface.
5. Board pocket = box 8.4 x 8.4 x 1.2 mm, ceiling
   `2.79 mm` below the outer surface (so 0.5 mm below the magnet pocket floor),
   floor `3.99 mm` below.
6. Marching cubes -> clean, float32 merge, light quadric simplification -> a
   watertight STL (checked after reload). If the strong simplification opens the
   mesh, the script tries weaker settings and keeps whatever stays closed.

The gyroid lattice is **not** in the STL. It comes from the slicer settings in
`PRINT_NOTE.md`.

## Checks from the default v1 run (`out/sleeve_v1_index_tip_info.json`)
- Sleeve STL: 279,728 faces, watertight, 1 piece, volume 2012.3 mm^3,
  bounds 18.10 x 16.40 x 21.65 mm (tip 13.86 x 12.14 x 19.49 + 2 x 2.2 mm).
- Pad axis: contact point on the tip (-0.03, -9.36, -6.03) mm, outward direction
  (0, -0.707, +0.707); outer sleeve surface on the axis at (-0.03, -10.92, -4.47) mm.
  Solidified tip envelope volume 1616.6 mm^3 (raw tip link STL 1318.7 mm^3).
- Magnet pocket: Ø5.16 mm, floor 2.29 mm below the sleeve surface; magnet top
  0.6 mm below the surface; 0.5 mm wall to the board pocket ceiling.
- Board pocket: 8.4 x 8.4 x 1.2 mm, ceiling 2.79 mm, floor 3.99 mm below the
  surface (same depth as v0). Placeholder board 8 x 8 x 1.0 mm.
- **Curved top stays closed:** the minimum sleeve skin over the board pocket is
  0.66 mm, with no breakthrough (0 % of the board footprint). Boards of 6, 7 and
  8 mm square all stay closed (min skin 1.63, 1.20, 0.66 mm).
- **The stock tip link still needs a flat seat:** the board pocket overlaps the
  tip link envelope by up to 1.77 mm (43.6 mm^3); at the pad centre the flat
  seat for the board bottom face must be 1.59 mm deep. The tip link STL was not
  modified.
- Lip: opening reduced by 0.4 mm per side at the base rim.

## What is not in this first pass
- Real magnetometer board dimensions, thickness, position of its sensing
  element and wire exit. The board pocket is a plain box on the pad axis sized
  for the 8 x 8 x 1.0 mm placeholder; the real thickness, chip position and
  wire exit are **unknown**.
- Any structure to clamp the board, route wires, or hold the magnet other than
  a press fit.
- Any stiffness, force or magnetic field estimate.
- The tip link modification (flat seat / cavity) for the board.
- The TPU grade: the makerspace is closed, so the filament choice is a later
  plan for when the semester starts.
