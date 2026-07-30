# The mat, settled — cusps at E and W, and what that changes

Confirmed by the operator on 2026-07-30 against a photograph of the PRINTED mat.
This supersedes every earlier reading, including anything derived from
`track.png`.

## `track.png` IS NOT THE PRINTED MAT

Measured at its N and E junctions, `track.png` has plain square T-junctions —
the road tees into the rail inside 10 px, with no fillet anywhere. The printed
mat has filleted Y junctions. **Do not measure geometry off that file.** It is
kept only because it is the right *colours*.

## The shape

Two rounded-rectangle lobes, one above the other, **sharing the horizontal
spine**, meeting at a **cusp** at each end. That is the operator's "two
rectangles with rounded corners that coincide", and the shared edge is the
spine. A vertical road crosses the spine at the hub.

    N and S:  the vertical road tees into the top and bottom rails (square)
    C:        a genuine square four-way -- the only place a pivot is paid for
    E and W:  a CUSP. No square, no tee, and NO STRAIGHT RAIL THROUGH IT.

### The cusp, exactly

At the east end, with `SPOKE_EC_STRAIGHT` = 35 and `CORNER_R` = 10:

    upper rim ... (45, +20.5)
                       |
                       |          <- rail, exists only for |y| >= CORNER_R
                  (45, +10)
                        \  NE arc, radius 10, quarter turn, length 5*pi
                         \
    spine ==============(35, 0)   <- THE CUSP. Both arcs end here, both
                         /           tangent to the spine. One point.
                        /  SE arc
                  (45, -10)
                       |
                       |
    lower rim ... (45, -20.5)

**The segment of rail from (45, −10) to (45, +10) DOES NOT EXIST.** That is the
change. A car coming south down the right rail cannot continue south through E
— it must curve west into the spine. West is the mirror.

Arc length is `pi/2 * CORNER_R` = 5*pi = 15.708 cm, which is `FILLET_ARC`, and
`SPOKE_EC_STRAIGHT + CORNER_R = OUTER_W/2` still closes exactly.

## What that breaks, and it is load-bearing

**The rim is no longer a lap.** There is no closed circuit around the outside
— the cusps interrupt it at both ends. Anything that assumed "run the rim
clockwise" now has to be re-expressed as running a LOBE:

    upper lobe:  cusp(35,0) -> NE arc -> right rail -> top rail -> left rail
                 -> NW arc -> cusp(-35,0) -> spine -> back to (35,0)

    lower lobe:  the mirror, through the SE and SW arcs

Each lobe IS a closed loop. The cops patrol a lobe; the robbers run a lobe.
Whoever writes the routes must re-derive them from this, not patch the old
ones — a route that drives straight through E is now driving over navy.

## Representation in the trace

`mat.outer` becomes a LIST of polylines, not one closed loop: the upper rim
run and the lower rim run, each open, each ending at a fillet tangent point
(±45, ±10). `mat.fillets` keeps its four arcs, NE SE NW SW, each ending on the
cusp at (±35, 0). `mat.cross_h` stays the spine, `mat.cross_v` stays the
vertical road. Nothing may be drawn between (45,−10) and (45,+10), or between
(−45,−10) and (−45,+10).

`nodes.E` / `nodes.W` at (±45, 0) are now definitively NOT on any road — they
sit in open navy where the deleted rail used to be. Keep them as labels only.

## Still assumed, not taped

The fillet radius is the operator's 10 cm and the arc length their 5*pi. The
rim's overall width and height, the bank's north gap, and every
`robot_tuning` value marked UNCALIBRATED remain assumed. Say "assumed" or
"provisional"; never quote one as measured.
