# Base connector-panel cover

A printed cover over the cable connector panel on the back of the LBR iiwa 7 R800 base (X651 Han, X76 push-pull and the second Han). It hangs from two brackets that rest on the rear foundation-stud nuts, so nothing is drilled or stuck to the robot. The model is parametric OpenSCAD: [`base_port_cover.scad`](base_port_cover.scad). Its header gives the coordinates, every part and the screw maths.

![Cover from behind](concept_rear.png)

## Status

| Part | State |
| --- | --- |
| `bracket_l`, `bracket_r` | Fitted on the robot (second print, after moving `stud_y` forward to -57 mm). |
| `hood` | v1 fitted. The print failed where the dome starts to narrow, so v1 is the straight dome only, trimmed at its open end. It covers all three plugs and the cables leave through the open end. |
| `saddle`, collar | Not printed. The collar is sized for NW36 split corrugated loom (42.5 mm over the ribs), which is not bought yet. |

Planned v2: the neck and collar as a separate short piece that screws onto the dome's open end, sized to the loom once it is bought. That also keeps each print short enough not to wobble.

## Printing

STLs are in [`stl/`](stl). PETG on the textured PEI plate, 6 walls.

- `bracket_l`, `bracket_r`: flat on the ear, no supports.
- `hood_v1`: the straight dome only, the version fitted on the robot. Print this one for now. On its open back (the panel-side rim on the bed), no supports, outer brim 8 mm. 122 mm tall.
- `hood`: the full hood with the neck and collar (v2 work in progress). Its first print failed where the dome narrows; it has since had overhang fixes but has not been printed again. Same setup as `hood_v1`, 237 mm tall.
- `washer`: print 8. `stud_knob`: print 2 (or use steel M8 nuts with `stud_washer`).

## Hardware

Only screws from the lab drawer, threading into printed pilot holes:

- 4x M4, 23 mm overall: bracket plates to the hood's screw pads, with a printed washer under each head.
- 4x M5, 20 mm overall: hood collar tabs to the saddle (v2 only).

## Fitting

1. Screw both brackets loosely to the hood (one M4 and washer through each slot into the pad behind it).
2. Lower the whole cover straight down over the plugs; the bottom is open, and each bracket's tongue drops onto its stud.
3. Push it forward until the rim meets the panel.
4. Put the stud knobs on, then tighten the four M4s.

The slots let each bracket move ±5 mm along the hood and ±3 mm in height, and each stud ±4 mm across and ±2.5 mm fore-aft. A strip of thin foam on the rim closes the 1 mm gap to the panel.

## Changing it

Edit the parameters at the top of the `.scad` file, then export a part with, for example, `openscad --backend=manifold --export-format binstl -D 'part="hood_v1"' -o stl/hood_v1.stl base_port_cover.scad`. Numbers marked EST in the file come from photos; the bracket fit confirmed the stud position.
