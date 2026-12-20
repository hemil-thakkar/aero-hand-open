# Slip-on tactile sensor sleeve (v3)

Software-only, parametric CAD for a TPU thimble that slips over the Aero Hand
Open fingertip link. The sleeve carries a disc magnet at the pad centre. A
magnetometer board sits in a pocket under it on the finger side, separated from
the magnet by a 0.5 mm wall. The sleeve wall is meant to be printed as gyroid
with no top or bottom solid layers, so the lattice itself is the contact
surface.

**All values are first guesses to be tuned on a test print. No material
values were measured and no forces or numbers are invented.**

**v3 changes:**
- **Raised sleeve top, no cut in the tip link.** The outer sleeve top over the
  board pocket is raised by **2.6 mm** along the pad axis (full raise over the
  pocket plus a 1.5 mm margin, blended back to the normal 2.0 mm wall over
  1.5 mm). The magnet + board pocket stack moves outward by the same 2.6 mm.
  The board pocket now cuts **0 mm** into the stock tip link (v2 cut 2.40 mm).
  The tip link STL is not modified. Choice made: raised top, no flat seat.
- **Base is open.** The sleeve fit envelope is now the convex hull of the tip
  link, and the lip no longer fills across the opening. A fingertip can go in
  through the base; the lip still grips the rim (0.4 mm smaller per side).
- **Board pocket unchanged from v2:** 6.9 x 10.4 x 1.8 mm, sized from the
  fingertip geometry for a 1.6 mm (2-layer PCB) placeholder board, 6.5 x 10.0
  x 1.6 mm. The magnet pocket is unchanged (N52 disc, McMaster 5862K139).
- **Wire exit still unknown.** No wire channel yet. The wire exit is the
  opening where the board's wires leave the sleeve and run back along the
  finger.

## Files
| File | What it is |
| --- | --- |
| `sleeve.py` | Parametric generator (STL + section figure + checks JSON) |
| `out/sleeve_v3_index_tip.stl` | Current (v3) sleeve mesh (mm, tip link STL axes, watertight) |
| `out/sleeve_v3_index_tip_section.png` | v3 section A-A (through the magnet/board axis), section B-B (lateral) and a 3D view |
| `out/sleeve_v3_index_tip_info.json` | Parameters, derived pocket sizes and fit checks of the v3 run |
| `out/sleeve_v2_index_tip.stl` | v2 sleeve mesh (no raised top; board pocket cuts the tip link) |
| `out/sleeve_v2_index_tip_section.png` | v2 section figure |
| `out/sleeve_v2_index_tip_info.json` | v2 checks JSON |
| `out/sleeve_v1_index_tip.stl` | v1 sleeve mesh (8 x 8 x 1.0 mm board placeholder) |
| `out/sleeve_v1_index_tip_section.png` | v1 section figure |
| `out/sleeve_v1_index_tip_info.json` | v1 checks JSON |
| `out/sleeve_v0_index_tip.stl` | v0 sleeve mesh (10 x 10 x 1.0 mm board placeholder) |
| `out/sleeve_v0_index_tip_section.png` | v0 section figure |
| `out/sleeve_v0_index_tip_info.json` | v0 checks JSON |
| `PRINT_NOTE.md` | Orientation, gyroid settings, nozzle and first slicer values |

## Input meshes
The meshes are in `ros2/src/aero_hand_open_description/meshes/` and are stored
in **metres** (`sleeve.py` multiplies by 1000):

| Mesh | Extents (mm) |
| --- | --- |
| `right_index_tip_link.STL` (default base) | 13.86 x 12.14 x 19.49 |
| `right_middle_tip_link.STL` | 13.86 x 12.14 x 19.49 (same bounding box) |
| `right_index_distal_link.STL` | 14.04 x 14.69 x 30.58 (not used as base) |

The tip link is a thin open shell (a cap that mounts on the distal link) with
an open slot and socket. The sleeve fit envelope is therefore the **convex
hull** of the tip link: a solid fingertip shape that fills the internal
openings without changing the outer surface. The sleeve cavity is the offset
of that envelope, cut at the base plane, so the base stays open.

All coordinates are in the tip link STL frame (X lateral, Y depth, Z along the
finger; the pad faces -Y and the fingertip apex is at +Z).

## Run
```
pip install numpy scipy trimesh scikit-image matplotlib rtree shapely fast-simplification
python sleeve.py                          # default index tip sleeve (v3, raised top)
python sleeve.py --gap 0.25 --lip-press 0.5 --wall 2.0
python sleeve.py --top-raise 0 --tag sleeve_v3_noraise   # no raised top (cuts the tip link)
python sleeve.py --tip ../../ros2/src/aero_hand_open_description/meshes/right_middle_tip_link.STL
```
`python sleeve.py --help` lists every parameter. A run takes about 45 s and
voxel pitch is 0.1 mm, so dimensions are good to about +/-0.05-0.1 mm.

## Parameters (defaults are first guesses)
| Parameter | Default | Meaning |
| --- | --- | --- |
| `gap` | 0.2 mm | clearance between fingertip and sleeve cavity |
| `wall` | 2.0 mm | normal sleeve wall thickness (slicer turns it into gyroid) |
| `lip_press` | 0.4 mm | inner opening at the base rim is smaller than the fingertip by this per side |
| `lip_height` | 2.5 mm | the lip tapers back to the normal gap over this height |
| `mag_dia`, `mag_len` | 4.7625, 1.5875 mm | 1/16 x 3/16 in N52 disc (5862K139): 3/16 in OD, 1/16 in thick |
| `mag_radial_clear` | 0.2 mm per side | pocket diameter = magnet diameter + 2 x clear = 5.16 mm |
| `mag_axial_clear` | 0.1 mm | free space under the magnet |
| `mag_recess` | 0.6 mm | magnet top face below the (raised) sleeve surface on the axis |
| `wall_under_mag` | 0.5 mm | sleeve material between magnet bottom and board pocket |
| `board_w`, `board_l` | 6.5, 10.0 mm | board width (lateral) and length (along the finger) from the fingertip geometry scan |
| `board_t` | 1.6 mm | 2-layer PCB thickness placeholder (chip position and wire exit unknown) |
| `board_clear` | 0.2 mm | clearance on every board side -> pocket 6.9 x 10.4 x 1.8 mm |
| `board_open_below_floor` | 3.5 mm | the pocket is also cut this far below the board floor so it opens to the finger cavity |
| `top_raise` | 2.6 mm | outer sleeve top raised by this along the pad axis over the pocket (v3) |
| `raise_margin` | 1.5 mm | raised top extends this far beyond the board pocket footprint |
| `raise_blend` | 1.5 mm | linear taper from the raised top back to the normal wall |
| `pad_angle_deg` | 45 deg | pad axis: 0 = pad side (-Y), 90 = fingertip apex (+Z) |
| `pad_x` | 0 mm | lateral position of the pad axis |
| `pitch` | 0.1 mm | voxel size of the internal distance-field grid |

## How it is built
1. Voxelize the tip link STL (z-ray parity) and its convex hull, compute a
   signed distance field from the hull (the solid fit envelope). Extend the
   solid straight down below the base plane so the flat base face does not
   close the sleeve base.
2. Sleeve material = `gap <= distance <= gap + wall + top_raise * w`, where
   `w` is 1 over the pocket footprint + `raise_margin` and tapers to 0 over
   `raise_blend`. Cut at the base plane `z >= base` (open base).
3. Lip = extra material at the open end: the inner opening is `lip_press`
   smaller than the fingertip at the base rim and tapers back to `gap` over
   `lip_height`.
4. Magnet pocket = cylinder of Ø5.16 mm, cut from the raised top down to
   `mag_recess + mag_len + mag_axial_clear = 2.29 mm` below the raised outer
   top on the axis.
5. Board pocket = box 6.9 x 10.4 x 1.8 mm, ceiling 2.79 mm below the raised
   outer top (0.5 mm below the magnet pocket floor), open to the finger cavity.
6. Marching cubes -> clean, float32 merge, light quadric simplification -> a
   watertight STL (checked after reload).

The gyroid lattice is **not** in the STL. It comes from the slicer settings in
`PRINT_NOTE.md`.

## Board footprint limits from the fingertip geometry (v3)
The pocket is centred on the pad axis. I measured the sleeve skin over the
pocket with rays from outside to the pocket ceiling on a 0.05 mm grid. Rule:
the top stays closed, no breakthrough, and at least **0.5 mm** of sleeve
material over the whole pocket (5 layers at 0.10 mm). With 0.5 mm size steps
and a small margin for the 0.1 mm voxel pitch (target >= 0.55 mm), the largest
footprint is **board 6.5 x 10.0 mm** (pocket 6.9 x 10.4 mm), min skin 0.579 mm.
This is not the old placeholder: it comes from the scan.

| Board (W x L, mm) | Pocket (mm) | Min skin (mm) | At (U, V) (mm) | Result |
| --- | --- | --- | --- | --- |
| **6.5 x 10.0 (chosen)** | **6.9 x 10.4** | **0.579** | (3.45, -5.2) | closed, meets the rule |
| 7.0 x 10.0 | 7.4 x 10.4 | 0.386 | (3.7, -5.2) | width step up: below 0.5 |
| 6.5 x 10.5 | 6.9 x 10.9 | 0.447 | (3.45, -5.45) | length step up: below 0.5 |
| 6.5 x 10.25 | 6.9 x 10.65 | 0.526 | (3.45, -5.3) | 0.25 mm length step: borderline |
| 7.0 x 9.5 | 7.4 x 9.9 | 0.508 | (3.7, -4.95) | borderline, below the margin |
| 7.5 x 10.5 | 7.9 x 10.9 | 0.038 | (-3.95, -5.45) | almost open |
| 8.0 x 8.0 (v1) | 8.4 x 8.4 | 0.379 | (4.2, -4.2) | closed but thin |
| 8.0 x 10.0 | 8.4 x 10.4 | -0.053 | (4.2, -5.2) | breaks through the top |
| 9.0 x 9.0 | 9.4 x 9.4 | -0.364 | (4.7, -4.7) | breaks through (0.7 % of pocket) |

**Limits that the geometry gives:**
- **Width (across the finger, lateral): max board 6.5 mm** (pocket 6.9 mm) at
  length 10.0 mm. The next 0.5 mm step, 7.0 mm, drops the skin to 0.386 mm.
  This is the tighter direction.
- **Length (along the finger): max board 10.25 mm** in 0.25 mm steps (skin
  0.526 mm); with 0.5 mm steps it is 10.0 mm (10.5 mm gives 0.447 mm).
- **Where the limit is:** the tightest spots are the two pocket corners on the
  **base side**, at the left and right **sides** (U = ±3.45 mm, V = -5.2 mm).
  The rounded top falls away from the pad axis toward the finger base and the
  sides, so the sleeve skin above the pocket ceiling is thinnest there. The
  apex-side corners (V = +5.2 mm) have more skin (about 0.8 mm).
- **Role of the magnet wall:** the 0.5 mm wall between magnet and board (plus
  the 2.29 mm magnet pocket depth) puts the board pocket ceiling 2.79 mm below
  the outer top. A shallower ceiling would allow a larger footprint; the
  raised top does not change this because it lifts the outer top and the
  pocket ceiling together.

## Checks from the default v3 run (`out/sleeve_v3_index_tip_info.json`)
- Sleeve STL: 139,766 faces, watertight, 1 piece, volume 2627.9 mm^3, bounds
  18.10 x 20.11 x 22.48 mm (v2 was 18.10 x 16.40 x 21.65 mm; the raised top
  adds 2.6 mm along the pad axis). Solid envelope (convex hull) volume
  1918.5 mm^3 (raw tip link STL 1318.7 mm^3).
- **Base open:** vertical rays through the base opening hit only the inside of
  the sleeve top, not a floor. Lip opening reduced by 0.4 mm per side at the
  rim.
- Pad axis: contact point on the tip (0.004, -9.361, -6.028) mm; unraised
  outer surface (0.004, -10.916, -4.472) mm; raised outer top on the axis
  (0.004, -12.755, -2.633) mm; outward direction (0, -0.707, +0.707).
- **Raised top:** +2.6 mm along the pad axis; raised region 9.9 x 13.4 mm
  (132.7 mm^2, pocket + 1.5 mm margin), 1.5 mm blend. The wall over the pocket
  grows from 2.0 mm to 4.6 mm; the outer top at the fingertip moves out 2.6 mm
  along the pad axis.
- Magnet pocket: Ø5.1625 mm, floor 2.2875 mm below the raised outer top on
  the axis; magnet top 0.6 mm below the raised surface; 0.5 mm wall to the
  board pocket ceiling.
- Board pocket: 6.9 x 10.4 x 1.8 mm (placeholder board 6.5 x 10.0 x 1.6 mm),
  ceiling 2.7875 mm and floor 4.5875 mm below the raised outer top.
- **Curved top stays closed:** minimum sleeve skin over the pocket is 0.579 mm,
  no breakthrough (0 % of the pocket footprint).
- **No cut into the stock tip link:** board pocket overlap with the stock tip
  link is 0.0 mm / 0.0 mm^3, minimum clearance 0.283 mm. Without the raised
  top the overlap would be 2.404 mm (105.4 mm^3); the minimum raise to clear
  the tip is 2.404 mm, so 2.6 mm leaves about 0.2 mm extra. The tip link STL
  was not modified. A flat seat would need to be 2.19 mm deep; it is not used.

## What is still open
- **Wire exit / wire channel:** unknown. The wire exit is the opening where
  the board's wires leave the sleeve and run back along the finger. Not
  modelled yet.
- Real magnetometer board width and length, chip position, and its height on
  the board. The thickness placeholder is 1.6 mm (2-layer PCB, from Hemil); the
  6.5 x 10.0 mm footprint is the geometric limit for the 6.9 x 10.4 mm pocket,
  not a real board.
- Any structure to clamp the board or hold the magnet other than a press fit.
- Any stiffness, force or magnetic field estimate.
- The TPU grade: the makerspace is closed, so the filament choice is a later
  plan for when the semester starts.
