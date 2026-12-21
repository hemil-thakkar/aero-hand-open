# SO-101 wrist mount for Aero Hand Open (v0)

This folder holds a parametric, 3D-printable mount that replaces the SO-101 gripper and carries the assembled Aero Hand Open on the SO-101 wrist roll servo. The wrist roll joint is free: only a Ø20 mm hub sits on the servo horn below Z = 6 mm.

The mount has **three printed parts**:

| File | Part | Z range (mm) | Role |
| --- | --- | --- | --- |
| `stl/so101_horn_hub.stl` | horn hub | 0..8 | Bolts to the SO-101 horn (4× M3 on 9.9 mm square). Ø8 spigot and Ø2.6 key pin lock into the base. |
| `stl/wrist_mount_base.stl` | base | 6..30.38 | Bottom plate with the official future-proof interface, PCB tray, and front port wall (XT30 boss + USB-C recess/hole). |
| `stl/wrist_mount_body.stl` | body | 12.7..44.18 | Cage walls, shelf, TTLinker pocket, hand top plate, 4 corner posts, back-stop finger. Open back. |

`stl/wrist_mount_assembly.stl` is the three parts placed together (not a printable part).
`wrist_mount_section.png` shows the assembly in 3D and one Y-Z section at X = 9.38 mm (through the XT30 port and hub axis).

Frame: origin at the SO-101 horn top face centre. +Z goes toward the hand, +X is width, +Y is the open back. The port wall is at -Y. Total height from the horn face is **44.18 mm** (base starts at Z = 6.0; hand face at Z = 44.18).

## Files

| File | What it does |
| --- | --- |
| `wrist_mount.py` | Parametric generator. Builds the 3 parts with trimesh + manifold3d, runs checks, writes STL files. |
| `measure_reference.py` | Re-measures the repo STEP/STL files and the SO-101 STL files. Writes `measurements.json`. |
| `measurements.json` | Measured values from the reference files. |
| `make_view.py` | Draws `wrist_mount_section.png` from the STLs and the measured reference meshes. |
| `stl/` | v0 STL output (hub, base, body, assembly placement). |
| `wrist_mount_section.png` | Render + section PNG. |

## Regenerate

Run from the repo root. Needs Python 3.12 with `trimesh`, `manifold3d`, `shapely`, `numpy`, `matplotlib`, `scipy`, `cascadio` (STEP → GLB for measuring).

```bash
python3 hardware/wrist_mount/wrist_mount.py --report /tmp/wrist_mount_report.json
python3 hardware/wrist_mount/wrist_mount.py --set wall_t=2.8 --set tt_key=0 --out /tmp/wm_try
python3 hardware/wrist_mount/measure_reference.py --so101-dir /tmp/so101_ref --out hardware/wrist_mount/measurements.json
python3 hardware/wrist_mount/make_view.py
```

`--out` selects the output folder. `--set name=value` overrides any parameter in the `Params` dataclass (repeatable). `--report` writes the parameter, derived and check log as JSON. The SO-101 reference files for `measure_reference.py` are the public files `Wrist_Roll_Follower_SO101.stl` / `Wrist_Roll_Pitch_SO101.stl` from `TheRobotStudio/SO-ARM100` (`STL/SO101/Individual/`); they are not stored in this repo.

The generator checks and stops on failure: watertight parts, SO-101 clearance below Z = 6, PCB pocket clearance 0.30 mm, open bottom insert pockets and centre hole, open pin well, PCB support ledge and lips, hand screw holes/counterbores, open ports, port wall seam, PCB slide-in path, assembly overlaps (hub/base/body), wire-channel distance to insert bosses, and the 30 × 30 mm bottom keep-out.

## Main parameters (`Params` in `wrist_mount.py`)

| Group | Parameter | Default | Note |
| --- | --- | --- | --- |
| Hand | `hand_square` | 26.88 | 4× M3 at ±13.44, measured |
| | `top_plate_t` | 4.0 | hand top plate |
| | `hand_cbore_d` / `hand_cbore_depth` | 7.0 / 2.6 | flanged Torx T10 head, measured ~6.8 |
| SO-101 | `arm_hub_d` / `arm_hub_h` | 20.0 / 6.0 | hub only below Z = 6, measured |
| | `arm_square` | 9.9 | 4× M3 horn holes, measured 9.90 × 9.89 |
| | `arm_hole_d` / `arm_cbore_d` | 3.2 / 5.9 | measured Ø3.16 and Ø5.9-5.95 |
| | `arm_relief_d` | 6.5 | horn centre relief (lobole spec 6.5) |
| | `arm_stack_z` | 6.0 | everything except the hub starts at Z = 6 |
| Bottom | `adapter_square` / `adapter_center_d` | 26.88 / 8.2 | future-proof interface |
| | `insert_d` / `insert_depth` / `insert_cap_t` | 4.6 / 5.7 / 1.0 | McMaster 94459A140; base plate 6.7 thick |
| | `keepout_square` | 30.0 | centre keep-out free of pockets/wires |
| Body | `body_x` / `body_y_min` / `body_y_max` / `corner_r` | 64 / -23 / 25.2 / 12 | outer envelope |
| | `wall_t` / `pocket_wall` | 2.4 / 2.0 | body wall / PCB rim wall |
| | `post_x` / `post_y` | 27.0 / 16.0 | base-to-body screw pattern |
| PCB | `pcb_cy` | 1.2 | board centre Y in mount frame |
| | `pcb_t` | 1.6 | stated board thickness (STEP 1.0, KiCad 1.09) |
| | `pocket_clear` / `pocket_extra_depth` | 0.3 / 0.5 | per side / depth = board + 0.5 |
| | `pcb_bottom_clear` | 2.5 | pin well under the board (measured pins 2.42 below PCB bottom) |
| | `lip_w` / `lip_t` | 1.0 / 1.0 | edge lips |
| | `tt_x` / `tt_y` / `tt_t` / `tt_y0` | 35 / 21 / 8.3 / 3.0 | TTLinker pocket |
| | `tt_key` | 4.0 | pocket corner key; 0 = no key |
| Connectors | `xt30_hole_w` / `xt30_hole_h` | 12 / 7 | overmold-size hole |
| | `usbc_hole_w` / `usbc_hole_h` | 12 / 6.5 | overmold-size hole |
| | `xt30_face_proud` | 0.5 | XT30 face is 0.5 mm proud of the boss face |
| | `port_margin` | 3.0 | USB outer recess margin |
| Other | `channel_w` / `channel_d` / `channel_x` | 3.0 / 1.5 / 26.0 | wire channels in base top |
| | `top_slot_w` / `top_slot_h` / `top_slot_cy` | 14 / 14 / -7 | cable slot in top plate + shelf |

Derived values: `z_floor_pcb = 15.2`, `z_lip_pcb = 17.3`, `z_pcb_rim_top = 18.3`, `z_comp_top = 27.88`, shelf `28.38..30.38`, TT lips at `39.18`, top plate underside `40.18`, top `44.18`.

## Dimensions measured from the real files

Measured by `measure_reference.py` (see `measurements.json`):

- **Hand palm base** (`ros2/src/aero_hand_open_description/meshes/right_base_link.STL`; the path `hardware/CAD/right_base_link.STL` given in the task does not exist in the repo): wrist face Z = 0; 4 insert holes Ø4.57 at (±13.4, ±13.4) (26.88 mm square); centre opening Ø14.98.
- **Hand STEP** `Aero_Hand_Open_Right.stp`: palm PCB `Aero_Hand_Open_Right_14` X −40.9..−0.1, Y −20.4..22.6, Z −99.3..−98.3 (1.0 mm thick); wrist sleeve part `_12` Z −106..−100.3, 5.7 mm tall at the 26.88 mm square, wrist centre (−7.5, 0).
- **Hand PCB assembly** `Aero-Hand-Open-Right.step`: board mesh X 0.003..40.753, Y −43..0, Z 0..1.0; KiCad `Edge.Cuts` polygon area **1362.38 mm²**, 20 vertices (outline mapped to the STEP frame and used for the pocket).
  - Tallest component: C1 top Z = 12.08 above board bottom = **11.08 mm above board top**.
  - Through-hole Molex J1–J7 pins reach **Z = −2.42** (2.42 mm below the PCB bottom). The base has a 2.5 mm deep pin well; the board rests on a 1.5 mm ledge at Z = 15.2.
  - XT30 J8: X 4.35..17.65, Y −15.70..−1.75, Z −1.58..5.91. Mating face is at local Y = −1.75 (1.75 mm inside the board edge Y = 0); body centre above board top 2.41 mm. The body overhangs the diagonal board edge, so the PCB rim has a cutout there.
  - XIAO U3: X 21.68..39.46, Y −21.40..1.08, Z 0.84..5.29. USB-C shell is 8.94 mm wide, Z 2.09..5.29, overhangs the board edge to local Y = +1.08 by 1.08 mm; shell centre 2.69 mm above board top. The XIAO sits 1.29 mm from the board edge at local X = 40.75; that is why the left PCB lip overhangs by 1.0 mm only.
  - For reference: XIAO standalone STEP board 17.78 × 20.96 × 1.45 mm, shield can 18.84 × 12.6 × 4.2 mm.
- **Official mount adapters** (`hardware/CAD/mount_adapters/`): Piper and G1 converters top face at Z = −106 in the hand STEP, Ø52.2 footprint, 4× Ø3.6 holes on the 26.88 mm square and Ø15 (Piper) or Ø8.0 (G1/threaded) centre hole; 135 degrees adapter STL bounds checked as well. This confirms the 26.88 square, centre=wrist axis and the 8.2 mm centre clearance hole.
- **SO-101** `Wrist_Roll_Follower_SO101.stl`: bounds X −35.2..30.0, Y −24.22..27.78, Z −0.05..105.38; horn holes Ø3.2 at x = −5.24 / +4.66 and y = −5.15 / +4.76 → **9.90 mm square**; counterbores Ø5.9 at Z ≈ 4..5.8; horn loop Ø5.35; body widens at Z ≈ 6. lobole `so101_gripper_spec.py` confirms `hole_pitch 9.9`, `centre_relief_dia 6.5`, `hub_dia 20.0`, `stack_z 6.0`; wrist bracket reaches up to 4.73 mm past the horn face at r 12..25 mm and 1.3 mm out to r 40 mm, roll range ±160° (URDF ±2.74..2.84 rad).

## Placeholders and assumptions

- **TTLinker board**: only the given size 35 × 21 × 8.3 mm is known; there is no STEP/STL in the repo. Pocket, lip and corner key are modelled as a plain box. The 4 mm corner key at (X = −17.8, Y = 3.0) needs a matching 4 mm × 4 mm chamfer on the module's corner at (−17.5, 3.3). Set `tt_key=0` to remove the key if that corner cannot be cut. Connector and cable positions on the TTLinker are not known.
- **SO-101 revision**: all SO-101 values come from the published `Wrist_Roll_Follower_SO101.stl` (plus the lobole spec). The arm version Hemil's friend has is not known. A different follower revision may change the hub, the 9.9 mm square or the bracket clearance. Confirm with a caliper before printing.
- **Hub fixing**: the hub uses a printed Ø2.5 pilot for one M3×10 countersunk screw through the base centre hole. This is not a heat-set insert. It holds by hand-tap/self-tap; check after assembly.
- **Horn screws**: 4× M3×6 pan head assumed for hub-to-horn. The horn hole thread depth is not published.
- **Hand screw stack**: M3×10 flanged Torx T10 assumed 2.4 mm head height and 7.6 mm under-head length (measured head Ø ≈ 6.8). The mount top plate is 4 mm; with a 2.6 mm deep counterbore, 1.4 mm sits in the plate and 6.2 mm goes into the hand inserts (insert 5.7 mm). Check against the real screw.
- **PCB thickness**: the task says 1.6 mm, the STEP board is 1.0 mm and KiCad says 1.09 mm. The pocket is built for 1.6 mm (`pcb_t`) and places components relative to the board top. Check the real board.
- **Mount height**: 44.18 mm from the horn face (38.18 mm above Z = 6). Most of it is the 2.5 mm pin well under the PCB. If the through-hole leads are trimmed flush, reduce `pcb_bottom_clear` (for example `--set pcb_bottom_clear=0.5`) and regenerate to make the mount shorter.
- **Overmolds**: the XT30 12 × 7 mm and USB-C 12 × 6.5 mm holes follow the task sizes (XT30 body 9.9 × 5.0, USB-C shell 8.94 × 3.2 measured). Real overmolds were not measured.
- **Bottom interface**: assumes the official adapters bolt to the 26.88 mm square and 8.2 mm centre hole in the bottom face; this matches the measured adapters. The wire channels are 1.5 mm deep × 3 mm wide at X = ±26 and stay 8.7 mm from the insert bosses.

## Bill of materials (hardware)

| Qty | Item | Where |
| --- | --- | --- |
| 8 | McMaster 94459A140, M3 × 5.7 heat-set insert | 4 in base bottom (adapters), 4 in body post bottoms |
| 4 | McMaster 96817A322, M3 × 10 rounded flanged Torx T10 screw | body top plate to hand wrist inserts |
| 4 | M3 × 6 pan head screw | hub to SO-101 horn |
| 4 | M3 × 12 countersunk screw | base bottom to body posts |
| 1 | M3 × 10 countersunk screw | base centre to hub spigot pilot |
| — | Wire, 2× M2 × 6 screws optional | not needed: both boards use 1 mm edge lips |

## Print notes

- Material: PLA or PETG. 0.4 mm nozzle, 0.2 mm layers, 3 perimeters, 25–35 % infill.
- **Hub**: print with the hub face (Z = 0) on the bed, spigot and key pin up. No supports.
- **Base**: print with the bottom face (Z = 6) on the bed, port wall up. Add light supports under the 1.5 mm PCB ledge and the small lips, or bridge them.
- **Body**: print with the hand top plate (Z = 44.18) on the bed, cage up. Add supports under the shelf, TTLinker block and back-stop finger. The hand face gets the smooth bed finish.
- All STL files are in millimetres.

## Assembly

1. Bolt the hub to the SO-101 horn from the hub top with 4× M3×6 pan head screws (counterbores Ø5.9). The wrist roll joint turns freely with only the Ø20 hub below Z = 6.
2. Slide the base onto the hub: Ø8 spigot into the centre hole, key pin into the 2.8 mm blind hole at (0, +7). From the top, put 1× M3×10 countersunk screw through the 8.2 mm centre hole into the hub pilot and tighten. Do this before the PCB is fitted.
3. Slide the assembled hand PCB (components up) into the base tray from the open back. The board slides over the lowered back rim step, rests on the support ledge, passes under the left and front-left 1 mm lips, and stops 0.3 mm from the port wall. The XT30 shroud enters the boss hole and the USB-C shell enters the 12 × 6.5 mm hole.
4. Bolt the body to the hand top plate from below with 4× M3×10 Torx screws. The driver passes through the Ø8 access holes in the shelf. The hand must not be changed.
5. Lower the hand + body onto the base + PCB: body side walls go outside the base tray, the upper front wall sits on the base port wall top seam, the shelf covers the PCB, and the back-stop finger sits behind the PCB back edge. Bolt from below with 4× M3×12 countersunk screws into the body post inserts.
6. Slide the TTLinker module into its pocket from the open back (chamfer its corner 4 mm if the key is used). It stops at the front wall and sits under the 1 mm lips below the top plate.
7. Plug in XT30 and USB-C. To reach the hand inserts later, remove the 4 base-to-body screws and lift the base; the hand stays bolted to the body/hand.

## Known limits

- Not printed or fit-tested. Geometry is checked by the generator and by sampling the real PCB STEP against the printed parts (0 sample points inside the parts); physical fit is not verified.
- The palm base STL is not watertight; the render shows it for context only.
- Only one screw holds the base to the hub (through the centre hole). The key pin takes the torque; check the joint after the first drops.
- License: repository content is CC BY-NC-SA 4.0. This mount is a derivative work; keep attribution and share-alike.
