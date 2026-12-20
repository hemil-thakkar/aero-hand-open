# Print note - slip-on tactile sleeve v1 (index fingertip)

**Status: software only. Every value below is a FIRST GUESS to be tuned on a
test print. No material values were measured and no forces or stiffness
numbers are given. Nothing has been printed. The TPU grade waits until the
makerspace is open.**

Part: `out/sleeve_v1_index_tip.stl` (mm, same axes as the tip link STL).

## What the STL contains
- Solid sleeve wall (`wall = 2.0 mm`), cavity = fingertip + `0.2 mm` gap.
- Rolled-rim lip at the open end (inner opening `0.4 mm` smaller per side than
  the fingertip at the rim, tapering back over `2.5 mm`).
- Magnet pocket Ø5.16 mm, 2.29 mm deep from the sleeve surface on the pad axis
  (magnet 1/16 x 3/16 in N52 disc, McMaster 5862K139).
- Board pocket 8.4 x 8.4 x 1.2 mm under the magnet, 0.5 mm wall between
  magnet and board. **The board is a placeholder (8 x 8 x 1.0 mm).** The real
  board thickness, chip position and wire exit are unknown.
- v1 change: the board pocket is 8.4 x 8.4 x 1.2 mm (v0 was 10.4 x 10.4 x 1.2).
  The curved top over the pocket is closed (0.66 mm minimum skin).
- The STL is a **solid**. The gyroid lattice is made only by the slicer
  settings below (0 top layers, 0 bottom layers, gyroid sparse infill).

## First settings to try at the makerspace (all first guesses)

| Setting | First guess | Why |
| --- | --- | --- |
| Orientation | Open end (base) on the bed, fingertip apex up | Flat, stable base; lip prints on the first layers; magnet pocket prints last as a vertical hole |
| Position | Bed centre, magnet pocket facing up | No long travels before the thin walls |
| Nozzle | 0.2 mm | With a 0.4 mm nozzle, 2 perimeters per side leave no room for gyroid in a 2 mm wall |
| Layer height | 0.10 mm | Small enough for the 0.5 mm wall and the lip taper |
| Filament | TPU 95A (dry it first) | Softer TPU squishes more but the walls get floppy; 95A is the starting point. The makerspace TPU grade is not known yet |
| Nozzle / bed temp | 230 °C / 40 °C, nozzle 0.2 mm, line width 0.22 mm | Generic TPU starting point |
| Wall loops (perimeters) | 2, outer wall before infill, seam at the back (+Y) | 2 x 0.22 mm per side leaves ~1.1 mm for the lattice |
| Top solid layers | 0 | Exposes the gyroid as the contact surface |
| Bottom solid layers | 0 | Same, and keeps the lip and dome as lattice |
| Sparse infill pattern | Gyroid | As requested |
| Sparse infill density | 50 % | First guess. Lower = softer; raise if the lattice does not close |
| Sparse infill line width | 0.24 mm | Thin lines so gyroid fits the wall |
| Infill / wall overlap | 15 % | Default |
| Speeds | First layer 15 mm/s, outer wall 20 mm/s, inner wall 30 mm/s, infill 30 mm/s | Slow TPU so the thin lines do not tear |
| Supports | Off first | The dome spans only ~10 mm; TPU bridges short spans. Add manual tree support inside the cavity only if the dome sags |
| Brim | 3 mm, outer brim only | Optional; helps bed adhesion of a small TPU part |
| Part cooling fan | 30-50 % after layer 10 | Enough to shape TPU, not enough to hurt layer bonding |

## Check after the test print
1. Slip fit: the sleeve slides on from the fingertip apex to the base and the
   lip grips the base rim. Tune `--gap` and `--lip-press`.
2. Magnet: press 5862K139 into the top pocket. The magnet top should sit
   recessed below the sleeve surface. Tune `--mag-radial-clear` (0.2 mm per
   side now) and `--mag-recess` (0.6 mm now). Add a small drop of TPU-friendly
   adhesive only if it is loose.
3. Squish: press the pad. If it is too stiff, lower gyroid density (40-45 %) or
   try softer TPU; if the sleeve rolls over, raise density.
4. Pockets: the 0.5 mm wall and pocket floors print as perimeters only when top
   and bottom solid layers are 0. If they look leaky, raise wall loops to 3
   (leaves less room for gyroid) or add a local modifier with 2 solid layers on
   the pocket faces.

## Known limits of this first pass (read before printing)
- The board pocket is sized for a placeholder 8 x 8 x 1.0 mm board, to fit
  boards from about 6 to 8 mm wide. The real board size, thickness, chip
  position and wire exit are unknown and can still change the pocket.
- The curved sleeve top over the board pocket is closed in v1 (minimum skin
  0.66 mm, no breakthrough).
- The board pocket cuts up to 1.77 mm into the stock tip link envelope. The tip
  link needs a flat seat about 1.6 mm deep at the pad centre for the board, or
  the sleeve top must be raised. The tip link STL was not changed.
- Not printed, not measured. No force, stiffness or magnetic values are claimed.
