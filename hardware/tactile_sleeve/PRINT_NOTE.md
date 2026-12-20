# Print note - slip-on tactile sleeve v3 (index fingertip, raised top)

**Status: software only. Every value below is a FIRST GUESS to be tuned on a
test print. No material values were measured and no forces or stiffness
numbers are given. Nothing has been printed. The TPU grade waits until the
makerspace is open.**

Part: `out/sleeve_v3_index_tip.stl` (mm, same axes as the tip link STL).

## What the STL contains
- **Open base:** the sleeve slips over the fingertip from the base opening.
  The opening is the fingertip outline, 0.4 mm smaller per side at the rim
  (rolled-rim lip, tapering back to the 0.2 mm gap over 2.5 mm).
- Normal sleeve wall `2.0 mm`, cavity = fingertip + `0.2 mm` gap. The fit
  envelope is the convex hull of the tip link (the tip link's open slot is
  spanned, not filled by the sleeve).
- **Raised top:** the outer sleeve top over the board pocket is raised by
  **2.6 mm** along the pad axis (over the pocket + 1.5 mm margin, blended over
  1.5 mm). This keeps the board pocket out of the stock tip link (no flat seat,
  tip link STL unchanged). The outer top at the fingertip is 2.6 mm higher.
- Magnet pocket Ø5.16 mm, 2.29 mm deep from the raised sleeve surface on the
  pad axis (magnet 1/16 x 3/16 in N52 disc, McMaster 5862K139).
- Board pocket **6.9 x 10.4 x 1.8 mm** under the magnet, 0.5 mm wall between
  magnet and board, open to the finger cavity. **Board placeholder:
  6.5 x 10.0 x 1.6 mm** (1.6 mm = 2-layer PCB, from Hemil; footprint is the
  largest one the fingertip geometry allows with 0.5 mm skin over the pocket,
  min skin 0.58 mm). The chip position and wire exit are unknown.
- There is **no wire channel yet** (the opening where the board's wires leave
  the sleeve and run back along the finger).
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
| Supports | Off first | The dome spans only ~10 mm; TPU bridges short spans. The raised top adds a step of 2.6 mm over a 1.5 mm blend, which prints without support. Add manual tree support inside the cavity only if the dome sags |
| Brim | 3 mm, outer brim only | Optional; helps bed adhesion of a small TPU part |
| Part cooling fan | 30-50 % after layer 10 | Enough to shape TPU, not enough to hurt layer bonding |

## Check after the test print
1. Slip fit: the fingertip goes into the open base of the sleeve. Check that
   the base opening passes over the tip link and the lip grips the base rim.
   Tune `--gap`, `--lip-press` and `--lip-height`.
2. Magnet: press 5862K139 into the top pocket. The magnet top should sit
   recessed below the raised sleeve surface. Tune `--mag-radial-clear`
   (0.2 mm per side now) and `--mag-recess` (0.6 mm now). Add a small drop of
   TPU-friendly adhesive only if it is loose.
3. Squish: press the pad. If it is too stiff, lower gyroid density (40-45 %) or
   try softer TPU; if the sleeve rolls over, raise density.
4. Pockets: the 0.5 mm wall and pocket faces print as perimeters only when top
   and bottom solid layers are 0. If they look leaky, raise wall loops to 3
   (leaves less room for gyroid) or add a local modifier with 2 solid layers on
   the pocket faces.
5. Board pocket: try the real board in the 6.9 x 10.4 x 1.8 mm pocket. If the
   real board is smaller or a different shape, change `--board-w/--board-l` and
   rerun.

## Known limits of this first pass (read before printing)
- The board placeholder footprint (6.5 x 10.0 mm) is the largest the fingertip
  geometry allows with the 0.5 mm skin rule; the real board footprint, chip
  position and wire exit are unknown, and there is no wire channel yet.
- The raised top keeps the board pocket out of the stock tip link (overlap
  0.0 mm, minimum clearance 0.28 mm). The tip link STL was not changed.
- Not printed, not measured. No force, stiffness or magnetic values are claimed.
