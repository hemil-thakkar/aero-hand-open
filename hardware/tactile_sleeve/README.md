# Slip-on tactile sensor sleeve (v2)

Software-only, parametric CAD for a TPU thimble that slips over the Aero Hand
Open fingertip link. The sleeve carries a disc magnet at the pad centre. A
magnetometer board (PLACEHOLDER) sits in a pocket under it on the finger side,
separated from the magnet by a 0.5 mm wall. The sleeve wall is meant to be
printed as gyroid with no top or bottom solid layers, so the lattice itself is
the contact surface.

**All values are first guesses to be tuned on a test print. No material
values were measured and no forces or numbers are invented.**

**v2 change:** the board thickness placeholder is now **1.6 mm** (a 2-layer
PCB, from Hemil). The board footprint is no longer 8 x 8 mm: the script
scanned rectangles centred on the pad axis and picked the largest footprint
that keeps the curved top closed with at least 0.5 mm of sleeve material over
the whole pocket. The chosen placeholder board is **6.5 x 10.0 x 1.6 mm**
(pocket **6.9 x 10.4 x 1.8 mm**). Length runs along the finger, width across
it. The top stays closed (minimum skin 0.58 mm, no breakthrough). The magnet
pocket is unchanged (N52 disc, McMaster 5862K139). The chip position and the
wire exit are still **unknown**.

## Files
| File | What it is |
| --- | --- |
| `sleeve.py` | Parametric generator (STL + section figure + checks JSON) |
| `out/sleeve_v2_index_tip.stl` | Current (v2) sleeve mesh (mm, tip link STL axes, watertight) |
| `out/sleeve_v2_index_tip_section.png` | v2 section A-A (through the magnet/board axis), section B-B (lateral) and a 3D view |
| `out/sleeve_v2_index_tip_info.json` | Parameters, derived pocket sizes and fit checks of the v2 run |
| `out/sleeve_v1_index_tip.stl` | Previous (v1) sleeve mesh, 8 x 8 x 1.0 mm board placeholder |
| `out/sleeve_v1_index_tip_section.png` | v1 section figure |
| `out/sleeve_v1_index_tip_info.json` | v1 checks JSON |
| `out/sleeve_v0_index_tip.stl` | First (v0) sleeve mesh, 10 x 10 x 1.0 mm board placeholder |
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
python sleeve.py                          # default index tip sleeve (v2)
python sleeve.py --gap 0.25 --lip-press 0.5 --wall 2.0
python sleeve.py --board-w 6 --board-l 9 --board-t 1.6 --tag sleeve_v2_board6x9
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
| `board_w`, `board_l` | 6.5, 10.0 mm | PLACEHOLDER board width (lateral) and length (along the finger); chosen by the fit scan |
| `board_t` | 1.6 mm | PLACEHOLDER board thickness: 2-layer PCB (from Hemil) |
| `board_clear` | 0.2 mm | clearance on every board side -> pocket 6.9 x 10.4 x 1.8 mm |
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
5. Board pocket = box 6.9 x 10.4 x 1.8 mm, ceiling
   `2.79 mm` below the outer surface (so 0.5 mm below the magnet pocket floor),
   floor `4.59 mm` below.
6. Marching cubes -> clean, float32 merge, light quadric simplification -> a
   watertight STL (checked after reload). If the strong simplification opens the
   mesh, the script tries weaker settings and keeps whatever stays closed.

The gyroid lattice is **not** in the STL. It comes from the slicer settings in
`PRINT_NOTE.md`.

## How the v2 board footprint was chosen
I measured the sleeve thickness over the pocket with rays from outside to the
pocket ceiling, on a 0.05 mm grid around the pad axis (`board_fit_scan` in the
info JSON). Rule for "fits cleanly": the top stays closed with no breakthrough
and at least **0.5 mm** of sleeve material over the whole pocket (5 layers at
0.10 mm). I added a small margin for the 0.1 mm voxel pitch (target >= 0.55 mm)
and stepped width and length in 0.5 mm. The pocket is always centred on the
pad axis, so the magnet sits over its centre.

| Board (W x L, mm) | Pocket (W+0.4 x L+0.4, mm) | Min skin (mm) | Result |
| --- | --- | --- | --- |
| **6.5 x 10.0 (chosen)** | **6.9 x 10.4** | **0.582** | closed, meets the rule |
| 7.0 x 10.0 | 7.4 x 10.4 | 0.389 | closed but thin, below 0.5 |
| 6.5 x 10.5 | 6.9 x 10.9 | 0.449 | closed but thin, below 0.5 |
| 7.0 x 9.5 | 7.4 x 9.9 | 0.514 | closed, borderline (below 0.55) |
| 7.5 x 10.5 | 7.9 x 10.9 | 0.038 | almost open |
| 8.0 x 8.0 (v1) | 8.4 x 8.4 | 0.387 | closed but thin |
| 8.0 x 10.0 | 8.4 x 10.4 | -0.048 | breaks through the top |
| 10.0 x 10.0 (v0) | 10.4 x 10.4 | -1.364 | breaks through over 5.8 % of the pocket |

So the next size up fails because the sleeve skin over the pocket drops below
0.5 mm, and a little further up it goes negative (breakthrough). The sleeve is
narrow across the finger (lateral, U), so a board longer along the finger and
narrower across it fits better than a square one.

## Checks from the default v2 run (`out/sleeve_v2_index_tip_info.json`)
- Sleeve STL: 279,728 faces, watertight, 1 piece, volume 2015.2 mm^3,
  bounds 18.10 x 16.40 x 21.65 mm (tip 13.86 x 12.14 x 19.49 + 2 x 2.2 mm).
- Pad axis: contact point on the tip (0.00, -9.36, -6.03) mm, outward direction
  (0, -0.707, +0.707); outer sleeve surface on the axis at (0.00, -10.92, -4.47) mm.
  Solidified tip envelope volume 1616.6 mm^3 (raw tip link STL 1318.7 mm^3).
- Magnet pocket: Ø5.16 mm, floor 2.29 mm below the sleeve surface; magnet top
  0.6 mm below the surface; 0.5 mm wall to the board pocket ceiling.
- Board pocket: 6.9 x 10.4 x 1.8 mm (placeholder board 6.5 x 10.0 x 1.6 mm),
  ceiling 2.79 mm, floor 4.59 mm below the surface.
- **Curved top stays closed:** minimum sleeve skin over the pocket is 0.58 mm,
  no breakthrough (0 % of the pocket footprint).
- **Cut into the stock tip link:** the board pocket overlaps the tip link
  envelope by up to 2.40 mm (105.4 mm^3). At the pad centre the flat seat for
  the board bottom face must be 2.19 mm deep (v1: 1.77 mm / 1.59 mm, because
  the PCB is now 1.6 mm thick instead of 1.0 mm). The tip link STL was not
  modified. **Choice still open: cut a flat seat in the tip link, or raise the
  sleeve top.**
- Lip: opening reduced by 0.4 mm per side at the base rim.

## What is not in this first pass
- Real magnetometer board dimensions, position of its sensing element and wire
  exit. The board thickness placeholder is 1.6 mm (2-layer PCB, from Hemil);
  the width and length are my chosen placeholder (6.5 x 10.0 mm) and the chip
  position and wire exit are **unknown**. No wire channel yet.
- Any structure to clamp the board, route wires, or hold the magnet other than
  a press fit.
- Any stiffness, force or magnetic field estimate.
- The tip link modification (flat seat / cavity) for the board.
- The TPU grade: the makerspace is closed, so the filament choice is a later
  plan for when the semester starts.
