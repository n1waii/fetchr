# Motion

The load is a rigid square. Four cables run from corner pulleys to holes in four posts. Cable length is the straight distance from a pulley anchor to a hook. The code does not model pulley radius, string stretch, or slack.

Positive cable millimeters mean the cable got shorter. The motor winds in. `+z` is up.

## Corners

| Motor | Anchor sign | Corner |
| --- | --- | --- |
| X | +X +Y | `++` |
| Y | -X +Y | `-+` |
| Z | -X -Y | `--` |
| A | +X -Y | `+-` |

## Load

The STL `export (3).stl` is the new load. The plate is 132 mm square and about 100 mm tall. Four posts stand at the corners. Each post has a hole in the top. Hole centers are 110 mm apart in X and in Y. The hook constants are half of that span.

| Constant | Value | Meaning |
| --- | --- | --- |
| `HOOK_X_MM` | 55 | hole center, half the X span |
| `HOOK_Y_MM` | 55 | hole center, half the Y span |
| Mass | 505 g | label only |

Hook constants are compile-time. A change needs `make program`.

## Frame

Measured at the pulley-bolt centers, with the load at the start pose. The drop is from the bolt height to the hole height. Both width readings were 33 cm. Both depth readings were 40 cm. The drop was about 10 cm at each corner.

| Constant | Value | Axis |
| --- | --- | --- |
| `FRAME_WIDTH_MM` | 330 | X span, A bolt to Z bolt, and X bolt to Y bolt |
| `FRAME_DEPTH_MM` | 400 | Y span, X bolt to A bolt, and Y bolt to Z bolt |
| `FRAME_HIGH_MM` | 100 | vertical drop at the pose you call `zero` |

`frame <width> <depth> <high>` stores these in RAM. A reset restores 330, 400, and 100. `zero` names the current hang as x=0 y=0 z=0. `zero` does not move the load. The chip has no encoder, so a restart does not restore the physical pose. Put the load back at the start spot, type `en`, then `zero`.

At x=0 y=0 z=0 the horizontal run from bolt to hole is 110 mm in X and 145 mm in Y. The drop is 100 mm. The straight string is about 208 mm.

Limits in the code: `|x| < width/2 - 55`, `|y| < depth/2 - 55`, and `z < high - 10`. With these frame numbers that is `|x| < 110`, `|y| < 145`, and `z < 90`.

## Bench result

Up and down stays level. Use `in all`, `out all`, or `xyz 0 0 dz`.

A straight XY move tilts. Example: `xyz 10 0 0` winds X and A in by about 5.1 mm and pays Y and Z out by about 5.5 mm. The far cables go slack. That side drops. The near cables stay tight and hold the high side.

Cause: sideways motion shortens one pair and lengthens the other. Extra length on the back pair is slack. The drop is only 100 mm, so a few millimeters of extra cable is enough. Up and down changes all four cables the same way, so no cable is asked to go slack.

These compensations did not remove the tilt:

- `xyz dx 0 dz` reels all four in. The load rises. The tilt stays.
- Reeling in only the low side also lifts the whole load.
- `all 2.7 -1.2 -1.2 2.7` was the best small straight move. It is about 3.5 mm toward +X and 1.5 mm up. Larger multiples still tilt. Changing the far-side term from -1.2 toward -1 was the next try. It is not a stored formula in the code.

Opposite corners stay level. Reel one corner in and pay the opposite corner out. Leave the other two cables unchanged.

- Toward the X pulley: `all 2.7 0 -2.7 0` (about +2.5 mm X and +2.0 mm Y).
- Toward the A pulley: `all 0 -2.7 0 2.7` (about +2.5 mm X and -2.0 mm Y).

Do those as two commands. Together they are about +5 mm X at the same height. One four-motor command with the same net lengths is the straight slide, and that slide tilts. Repeat the pair for a longer +X move. Three pairs are about 15 mm.

`all` does not update the stored pose. After a bench `all` move, type `zero` if that hang is the new start.
