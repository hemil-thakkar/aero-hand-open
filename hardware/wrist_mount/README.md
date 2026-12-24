# SO-101 wrist mount for Aero Hand Open (v0)

This folder holds a parametric, 3D-printable mount that replaces the SO-101 gripper and carries the assembled Aero Hand Open on the SO-101 wrist roll servo. The wrist roll joint is free: only a Ø20 mm hub sits on the servo horn below Z = 6 mm.

The mount has **three printed parts**:

| File | Part | Z range (mm) | Role |
| --- | --- | --- | --- |
| `stl/so101_horn_hub.stl` | horn hub | 0..8 | Bolts to the SO-101 horn (4× M3 on 9.9 mm square). Ø8 spigot and Ø2.6 key pin lock into the base. |
| `stl/wrist_mount_base.stl` | base | 6..31.7 | Bottom plate with the official future-proof interface, PCB tray, front port wall (XT30 boss + USB-C recess/hole), and the dedicated cable chain opening through the port wall. |
| `stl/wrist_mount_body.stl` | body | 12.7..45.5 | Cage walls, shelf, TTLinker pocket, hand top plate, 3 posts, back-stop finger. Open back. Left side is the straight cable chain lane. Right body wall has the Feetech junction board service bay. |

`stl/wrist_mount_assembly.stl` is the three parts placed together (not a printable part).
`wrist_mount_section.png` shows the assembly in 3D, a Y-Z section at X = 17.375 mm (through the XT30 port and hub axis), a Y-Z section at X = -25.0 mm (through the cable chain lane, its port wall opening and the R18 bend outside the wall), and an X-Y section at Z = 26.3 mm (through the junction board bay, its window and the plug path in the right body wall).

Frame: origin at the SO-101 horn top face centre. +Z goes toward the hand, +X is width, +Y is the open back. The port wall is at -Y. Total height from the horn face is **45.50 mm** (base starts at Z = 6.0; hand face at Z = 45.50).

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

The generator checks and stops on failure: watertight parts, SO-101 clearance below Z = 6, PCB pocket clearance 0.30 mm, open bottom insert pockets and centre hole, open pin well, PCB support ledge and lips, hand screw holes/counterbores, open ports, port wall seam, PCB slide-in path, assembly overlaps (hub/base/body), wire-channel distance to insert bosses, the 30 × 30 mm bottom keep-out, and the cable chain lane (chain envelope overlap with base and body = 0 mm³, lane clearance ≥ `chain_clear`, opening and wall band present, chain outside the 30 × 30 keep-out, no mount part in front of the port wall face), and the junction board service bay (board envelope overlap = 0 mm³, plug passage overlap = 0 mm³, window = plug overmold + 0.5 mm per side, window inside the pocket, pocket clearance 0.3 mm per side, lip present, window open with material around it, chamfer mouth present, port face flush to 0.5 mm proud, bay clear of chain lane / 30 × 30 keep-out / insert bosses / TTLinker pocket / XT30 and USB-C openings / PCB rim / posts).

`body_x` and `pcb_cx` are auto-computed in `main()` from the chain parameters unless you pass them with `--set`. Example: `--set chain_outer_w=13 --set chain_outer_h=10` shrinks the body to 64.8 mm wide and the mount back to 44.18 mm high.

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
| Body | `body_x` / `body_y_min` / `body_y_max` / `corner_r` | 74.8 / -23 / 25.2 / 5.0 | outer envelope (`body_x` auto) |
| | `wall_t` / `pocket_wall` | 2.4 / 2.0 | body wall / PCB rim wall |
| | `post_x` / `post_y` | 32.5 / 15.5 | two right base-to-body posts |
| | `post_bl_x` / `post_bl_y` | 30.0 / 18.0 | back-left post (X = -30, Y = +18); no front-left post |
| Cable chain | `chain_w` / `chain_h` | 10.0 / 10.0 | **assumed** internal chain size |
| | `chain_outer_w` / `chain_outer_h` | 18.0 / 15.0 | **assumed** outer link envelope |
| | `chain_bend_r` | 18.0 | **assumed** minimum bend radius R18 |
| | `chain_clear` | 1.0 | clearance per side around the outer envelope |
| | `chain_x_inner` / `chain_y_end` | -15.0 / 2.0 | lane inner edge (keep-out edge) / chain start Y |
| Junction board | `hub_board_w` / `hub_board_h` / `hub_board_t` | 18.0 / 14.0 / 1.6 | **assumed** board outline and thickness |
| | `hub_board_clear` / `hub_board_depth_extra` | 0.3 / 0.5 | pocket clearance per side / depth = board + 0.5 |
| | `hub_header_h` | 5.5 | **assumed** 5264-3P port face height above board |
| | `hub_port_face_proud` | 0.5 | port face proud of right outer wall (flush = 0) |
| | `hub_plug_w` / `hub_plug_h` | 8.5 / 6.0 | **assumed** 5264-3P plug overmold size |
| | `hub_window_w` / `hub_window_h` | 9.5 / 7.0 | window size (auto: plug + 0.5 mm per side) |
| | `hub_window_clear` / `hub_window_chamfer` | 0.5 / 1.0 | clearance per side over plug / chamfered mouth |
| | `hub_port_y_off` / `hub_port_z_off` | 0.0 / 0.0 | port centre offset from board centre |
| | `hub_cy` / `hub_cz` | 0.0 / 26.3 | bay centre Y / Z in mount frame |
| | `hub_bay_wall` | 1.9 | bay block wall around the pocket |
| PCB | `pcb_cx` / `pcb_cy` | 8.0 / 1.2 | board centre X (auto) / Y in mount frame |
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

Derived values: `z_floor_pcb = 15.2`, `z_lip_pcb = 17.3`, `z_pcb_rim_top = 18.3`, `z_comp_top = 27.88`, chain lane `X -35.00..-15.00`, `Z 12.70..29.70`, chain envelope `X -34..-16`, `Z 13.7..28.7`, shelf `29.70..31.70`, TT lips at `40.50`, top plate underside `41.50`, top `45.50`. Junction bay: board `X 30.80..32.40`, `Y -9.0..9.0`, `Z 19.3..33.3`; pocket `X 30.30..32.40`, `Y -9.3..9.3`, `Z 19.0..33.6`; window `Y -4.75..4.75`, `Z 22.8..29.8` (9.5 × 7.0 mm); port face `X = 37.9` (outer wall `X = 37.4`). The shelf bottom is `max(component top + shelf_clear, chain roof + chain_clear)`, so a shorter chain lowers the whole mount automatically.

## Hub cable chain (new task)

### Assumed chain size and source

No hub cable chain model, drawing or size is published in this repo or in `docs.tetheria.ai`. The chain is **assumed** to be a standard open drag chain, and every value is a parameter:

| Item | Assumed value | Source |
| --- | --- | --- |
| Internal cross-section | 10 × 10 mm | LDO cable chain guide (10×10 = internal 10×10); Olimex `DRAG-CHAIN-10X10` |
| Outer link envelope | 18 × 15 mm | Pi Hut 10×10 chain 17.5 × 15 mm; Maker Store 10×10 chain 18.1 × 15.2 mm |
| Minimum bend radius | R18 (18 mm) | LDO guide and Olimex `DRAG-CHAIN-10X10` (R18) |
| Smaller option | 7 × 7 internal, outer 10 × 13, R18 | salecnc 7×7 chain |

### Free space in v0 (before this change)

Measured along the path from the PCB front edge to the port wall:

- **Largest chain cross-section that can pass continuously from the PCB to the port wall in v0: 0 mm² (0 mm width × 0 mm height).** The chain does not fit.
- PCB front edge to port wall inner face gap: **0.3 mm**.
- Side corridor between PCB rim outer face (±22.675) and body wall inner face (±29.6): **6.925 mm wide × 15.68 mm high**; dead-ends at the closed port wall and is cut by the 4 posts (0.325 mm to the post edge).
- Bottom wire channels: **3.0 × 1.5 mm** each at X = ±26; dead-end and much smaller than any chain link.
- The v0 port wall has only the XT30 hole (12 × 7) and USB-C hole (12 × 6.5), so no chain can pass.

### What changed to fit the chain

- **Dedicated straight chain lane on the left side**, outside the 30 × 30 mm bottom keep-out: lane X -35.00..-15.00, Z 12.70..29.70 = **20.0 × 17.0 mm** duct (chain outer 18 × 15 + 1.0 mm clearance each side).
- **New opening in the base port wall** X -35..-15, Z 12.7..29.7: the chain runs straight through the wall face at Y = -23.0. A 2.0 mm wall band remains above the opening (Z 29.7..31.7).
- **Chain envelope**: X -34..-16, Z 13.7..28.7, straight run **25.0 mm** from Y = 2.0 (beside the PCB) to the port wall face Y = -23.0. Clearances: outer 1.00 mm, inner (PCB rim) 1.32 mm, floor 1.00 mm, roof 1.00 mm.
- **Bend radius**: the lane is straight, so the chain never bends inside the mount. The assumed R18 bend sits in free air in front of the port wall face (Y < -23). Nothing of the mount is in front of Y = -23. Bend keep-out outer radius = R18 + outer height 15 = **33.0 mm** from the bend centre.
- **Body wider**: `body_x` 64 → 74.8 mm (auto), `corner_r` 12 → 5, PCB shifted right to `pcb_cx = 8.0` (auto) so its left rim ends at X = -14.675, clear of the lane.
- **3 posts instead of 4**: right posts at (32.5, ±15.5) and back-left post at (-30, +18). The front-left post was removed; it sat in the chain lane. Base-body screws: 3× M3×12; inserts: 7 total.
- **Height**: 44.18 → **45.50 mm** from the horn face, because the shelf bottom rises to the chain roof + 1.0 mm clearance.

### What Hemil must measure on the real arm

1. **Chain outer width** (links, not internal) in mm. It must be ≤ 18.0 mm (`chain_outer_w`) for the current lane.
2. **Chain outer height** in mm. It must be ≤ 15.0 mm (`chain_outer_h`) for the 17.0 mm duct height.
3. **Minimum bend radius** in mm. Assumed R18 (`chain_bend_r`); the bend must stay outside the port wall face (Y = -23).
4. Also check the bend direction (up, down or sideways) and the distance from the port wall to the servo PCB connector, so the R18 bend has room in free air.

If a measured value is larger, set it (`--set chain_outer_w=... --set chain_outer_h=... --set chain_bend_r=...`) and regenerate. `body_x` and the shelf height follow automatically. If the chain is wider than about 18 mm, the body gets wider than the hand; check that it still clears the arm and the hand.

## Feetech servo junction board service bay

### Published board data: not found

The junction board outline, thickness and port position are **not published** in this repo or in the published Aero Hand Open files. `hardware/Assembly/BOM.csv` line 57 only names "the Feetech junction boards that come with each servo" as an optional daisy-chain part; it gives no size, no drawing and no port position. No junction board CAD is in `hardware/`, `hardware/CAD/`, `hardware/PCB/` or the hand STEP. A web check also found no published outline for this board.

The mount therefore uses a clearly named **assumed** parameter set, sized from a standard Feetech 5264-3P connector (2.5 mm pitch, 3-pin):

| Item | Assumed value | Parameter |
| --- | --- | --- |
| Board outline (W × H) | 18 × 14 mm | `hub_board_w` / `hub_board_h` |
| Board thickness | 1.6 mm | `hub_board_t` |
| Board pocket | board + 0.3 mm per side, depth board + 0.5 mm | `hub_board_clear` / `hub_board_depth_extra` |
| Port face above board | 5.5 mm | `hub_header_h` |
| Port position on board | centred (offset 0, 0) | `hub_port_y_off` / `hub_port_z_off` |
| Plug overmold (W × H) | 8.5 × 6.0 mm | `hub_plug_w` / `hub_plug_h` |

### What was added

- **Service bay in the right body wall**: a thickened wall block `X 29.8..37.4`, `Y -11.2..11.2`, `Z 18.5..35.5` (the block is part of `wrist_mount_body.stl`). It sits above the PCB rim top (Z = 18.3), between the two right posts (0.3 mm gap), and below/beside the TTLinker block.
- **Board pocket**: `X 30.30..32.40`, `Y -9.30..9.30`, `Z 19.00..33.60` = 18.6 × 14.6 × 2.1 mm. It is open toward the inside (-X) so the board drops in from the open top during assembly. A 1 mm wide × 1 mm thick **lip ring** on the pocket opening holds the board against the pocket floor.
- **Port window**: **9.5 × 7.0 mm** (`Y -4.75..4.75`, `Z 22.8..29.8`), through the 4.0 mm wall between the pocket floor and the outer wall. The window is sized to the assumed plug overmold plus 0.5 mm per side: 8.5 × 6.0 mm overmold + 0.5 mm per side = **9.5 × 7.0 mm**. The mouth has a 1.0 mm chamfer or lead-in (9.5 × 7.0 to 11.5 × 9.0 at the outer face) so the plug finds the hole. `hub_window_w` and `hub_window_h` follow `hub_plug_w` / `hub_plug_h` automatically unless you set them with `--set`.
- **Port face**: the free 5264-3P port faces straight out along +X. Its face is at `X = 37.90`, **0.5 mm proud** of the outer wall at `X = 37.40`. The plug goes straight in from outside, by hand, with the hand mounted and the mount closed.
- **Clearance to the rest of the mount**: bay X min 29.8 > chain lane X max -15 (chain lane untouched and still straight); X min > 15 (30 × 30 keep-out untouched); Z min 18.5 > insert bosses top 11.7; X min > 19.8 (TTLinker pocket); Y min -11.2 > port wall inner face -20.6 (XT30 and USB-C openings untouched); Z min 18.5 > PCB rim top 18.3; 0.3 mm clear of both right posts.

### What Hemil must measure on the real junction board

1. **Board size**: outline width (Y) and height (Z) in mm, and board thickness. Set `hub_board_w`, `hub_board_h`, `hub_board_t`.
2. **Port position**: where the free 5264-3P port sits on the board (offset from the board centre), and its **height above the board** (`hub_header_h`). The window centre follows the port centre.
3. **Connector and plug**: 5264-3P header footprint and plug overmold width/height (assumed 8.5 × 6.0 mm). The window is the plug overmold + 0.5 mm per side (9.5 × 7.0 mm now) and follows `hub_plug_w` / `hub_plug_h` automatically.

If the real board is larger, set the values (`--set hub_board_w=... --set hub_board_h=... --set hub_cz=...`) and regenerate. The generator stops if the pocket, window, lips, posts, PCB rim, chain lane, TTLinker pocket or ports conflict.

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
- **Feetech junction board**: no outline, thickness or port position is published. The service bay uses an assumed 18 × 14 × 1.6 mm board with a centred port 5.5 mm above the board, sized from a standard 5264-3P connector. Measure the real board and set the `hub_*` parameters.
- **Mount height**: 44.18 mm from the horn face (38.18 mm above Z = 6). Most of it is the 2.5 mm pin well under the PCB. If the through-hole leads are trimmed flush, reduce `pcb_bottom_clear` (for example `--set pcb_bottom_clear=0.5`) and regenerate to make the mount shorter.
- **Overmolds**: the XT30 12 × 7 mm and USB-C 12 × 6.5 mm holes follow the task sizes (XT30 body 9.9 × 5.0, USB-C shell 8.94 × 3.2 measured). Real overmolds were not measured.
- **Bottom interface**: assumes the official adapters bolt to the 26.88 mm square and 8.2 mm centre hole in the bottom face; this matches the measured adapters. The wire channels are 1.5 mm deep × 3 mm wide at X = ±26 and stay 8.7 mm from the insert bosses.

## Bill of materials (hardware)

| Qty | Item | Where |
| --- | --- | --- |
| 7 | McMaster 94459A140, M3 × 5.7 heat-set insert | 4 in base bottom (adapters), 3 in body post bottoms |
| 4 | McMaster 96817A322, M3 × 10 rounded flanged Torx T10 screw | body top plate to hand wrist inserts |
| 4 | M3 × 6 pan head screw | hub to SO-101 horn |
| 3 | M3 × 12 countersunk screw | base bottom to body posts |
| 1 | M3 × 10 countersunk screw | base centre to hub spigot pilot |
| — | Wire, 2× M2 × 6 screws optional | not needed: both boards use 1 mm edge lips |

## Print notes

- Material: PLA or PETG. 0.4 mm nozzle, 0.2 mm layers, 3 perimeters, 25–35 % infill.
- **Hub**: print with the hub face (Z = 0) on the bed, spigot and key pin up. No supports.
- **Base**: print with the bottom face (Z = 6) on the bed, port wall up. Add light supports under the 1.5 mm PCB ledge and the small lips, or bridge them. The chain opening is open at the top of the port wall, no support needed.
- **Body**: print with the hand top plate (Z = 45.5) on the bed, cage up. Add supports under the shelf, TTLinker block and back-stop finger. The hand face gets the smooth bed finish.
- All STL files are in millimetres.

## Assembly

1. Bolt the hub to the SO-101 horn from the hub top with 4× M3×6 pan head screws (counterbores Ø5.9). The wrist roll joint turns freely with only the Ø20 hub below Z = 6.
2. Slide the base onto the hub: Ø8 spigot into the centre hole, key pin into the 2.8 mm blind hole at (0, +7). From the top, put 1× M3×10 countersunk screw through the 8.2 mm centre hole into the hub pilot and tighten. Do this before the PCB is fitted.
3. Slide the assembled hand PCB (components up) into the base tray from the open back. The board slides over the lowered back rim step, rests on the support ledge, passes under the left and front-left 1 mm lips, and stops 0.3 mm from the port wall. The XT30 shroud enters the boss hole and the USB-C shell enters the 12 × 6.5 mm hole.
4. Bolt the body to the hand top plate from below with 4× M3×10 Torx screws. The driver passes through the Ø8 access holes in the shelf. The hand must not be changed.
5. Lay the hub cable chain into the left lane of the base, from the PCB connector side (Y ≈ 2) straight through the port wall opening. The chain leaves the mount straight at Y = -23; make the bend outside the wall.
6. Put the Feetech junction board into the right-wall service bay pocket (board from the inside, port facing +X into the window). Push it against the pocket floor under the 1 mm lip ring. Route the board's other port cable inside the mount to the servo bus.
7. Lower the hand + body onto the base + PCB + chain: body side walls go outside the base tray and the chain lane, the upper front wall sits on the base port wall top seam, the shelf covers the PCB and forms the lane roof, and the back-stop finger sits behind the PCB back edge. Check the chain clears the lane on all sides. Bolt from below with 3× M3×12 countersunk screws into the body post inserts.
8. Slide the TTLinker module into its pocket from the open back (chamfer its corner 4 mm if the key is used). It stops at the front wall and sits under the 1 mm lips below the top plate.
9. Plug in XT30 and USB-C. To add a servo later, push its 3-pin 5264 plug straight into the free port through the right-wall window (9.5 × 7.0 mm) from outside; the mount stays closed and the hand stays mounted. To reach the hand inserts later, remove the 3 base-to-body screws and lift the base; the hand stays bolted to the body/hand.

## Known limits

- Not printed or fit-tested. Geometry is checked by the generator and by sampling the real PCB STEP against the printed parts (0 sample points inside the parts, also after the PCB shift to `pcb_cx = 8.0`); physical fit is not verified.
- The hub cable chain is **assumed**: standard 10 × 10 mm chain, 18 × 15 mm outer, R18 bend. No chain data is published. The real chain width, height and bend radius must be measured (see above).
- The Feetech junction board is **assumed**: 18 × 14 × 1.6 mm board, centred port 5.5 mm above the board, 8.5 × 6.0 mm plug overmold. No board data is published. Measure the real board width, height, thickness and port position, and the real plug overmold width × height (see above).
- The mount is 1.32 mm taller than v0 (45.50 mm) because of the chain lane roof; with a smaller chain (for example 13 × 10 outer) it returns to 44.18 mm.
- The palm base STL is not watertight; the render shows it for context only.
- Only one screw holds the base to the hub (through the centre hole). The key pin takes the torque; check the joint after the first drops.
- License: repository content is CC BY-NC-SA 4.0. This mount is a derivative work; keep attribution and share-alike.
