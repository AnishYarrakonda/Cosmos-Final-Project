# Mat Graph — Provisional Geometry Working File

> **STATUS: NOTHING BELOW IS MEASURED.** Every number in this file is a provisional value
> pulled from the project's process guide (which stated pass/fail gate distances, not a
> survey of the mat) and cross-checked by eye against a photo of the physical mat. **No
> tape measure has touched the mat yet.** This file exists to be overwritten, edge by edge,
> as real measurements come in — see the Tier-1 / Tier-2 checklist below. Until then,
> treat every length here as "this is what the code currently assumes," never as fact.
>
> All numbers below come from running `python3 sim/config.py` and
> `python3 -m sim.mat` against `config/mat_config.json` on 2026-07-24. If you edit the
> JSON, re-run both and replace the tables below — don't hand-edit the numbers here.

## 1. The 8 edges

5 nodes (N, E, S, W on the outer rounded-rect loop, C the hub in the middle), 8 edges (4
quarter-arcs of the loop + 4 spokes to the hub). Lengths are measured along the white line
centreline, in inches.

| edge id | kind  | endpoints | length (in) | config key   |
|--------:|-------|-----------|-------------:|--------------|
| 0       | arc   | N–E       | 28.825        | `geometry.ARC_N_E`   |
| 1       | arc   | E–S       | 28.825        | `geometry.ARC_E_S`   |
| 2       | arc   | S–W       | 28.825        | `geometry.ARC_S_W`   |
| 3       | arc   | W–N       | 28.825        | `geometry.ARC_W_N`   |
| 4       | spoke | N–C       | 12.000        | `geometry.SPOKE_N_C` |
| 5       | spoke | C–S       | 12.000        | `geometry.SPOKE_C_S` |
| 6       | spoke | E–C       | 18.550        | `geometry.SPOKE_E_C` |
| 7       | spoke | C–W       | 18.550        | `geometry.SPOKE_C_W` |

Outer perimeter (sum of the 4 arcs): **115.300 in**.

Spokes are listed individually rather than as two symmetric pairs specifically so an
off-centre hub can be expressed without touching any code — `config.py`'s `validate()`
already checks vertical/horizontal hub offset and only warns (doesn't error) if it's
nonzero.

## 2. Shortest-path matrix (from `python3 -m sim.mat`, Floyd–Warshall over the 5 nodes)

```
               N       E       S       W       C
  N        0.000  28.825  24.000  28.825  12.000
  E       28.825   0.000  28.825  37.100  18.550
  S       24.000  28.825   0.000  28.825  12.000
  W       28.825  37.100  28.825   0.000  18.550
  C       12.000  18.550  12.000  18.550   0.000
```

This is exported flat (row-major, 25 floats) by `mat.shortest_path_flat()` for the robot to
carry — see Part D2 of `docs/pursuit_city_spec.md`.

## 3. Full transition table (from `python3 -m sim.mat`)

`TRANSITION[de_in][turn] -> de_out`, `-1` (shown as `-`) where no road exists:

```
  N->E     LEFT     -       STRAIGHT E->S    RIGHT    E->C    UTURN    E->N
  E->N     LEFT     N->C    STRAIGHT N->W    RIGHT    -       UTURN    N->E
  E->S     LEFT     -       STRAIGHT S->W    RIGHT    S->C    UTURN    S->E
  S->E     LEFT     E->C    STRAIGHT E->N    RIGHT    -       UTURN    E->S
  S->W     LEFT     -       STRAIGHT W->N    RIGHT    W->C    UTURN    W->S
  W->S     LEFT     S->C    STRAIGHT S->E    RIGHT    -       UTURN    S->W
  W->N     LEFT     -       STRAIGHT N->E    RIGHT    N->C    UTURN    N->W
  N->W     LEFT     W->C    STRAIGHT W->S    RIGHT    -       UTURN    W->N
  N->C     LEFT     C->E    STRAIGHT C->S    RIGHT    C->W    UTURN    C->N
  C->N     LEFT     N->W    STRAIGHT -       RIGHT    N->E    UTURN    N->C
  C->S     LEFT     S->E    STRAIGHT -       RIGHT    S->W    UTURN    S->C
  S->C     LEFT     C->W    STRAIGHT C->N    RIGHT    C->E    UTURN    C->S
  E->C     LEFT     C->S    STRAIGHT C->W    RIGHT    C->N    UTURN    C->E
  C->E     LEFT     E->N    STRAIGHT -       RIGHT    E->S    UTURN    E->C
  C->W     LEFT     W->S    STRAIGHT -       RIGHT    W->N    UTURN    W->C
  W->C     LEFT     C->N    STRAIGHT C->E    RIGHT    C->S    UTURN    C->W
```
(byte-for-byte from `python3 -m sim.mat` output, verified 2026-07-24)

(Reproduced verbatim from the real `describe()` output — see the "Directed-edge numbering"
section below for how to read a row.) Each row is keyed by the directed edge you just
arrived on; the four columns are the turn you take at the node you just arrived at. Rows
arriving at a rim node (N, E, S, W) have exactly one `-` (rim nodes are degree 3 — one turn
has no road). Rows arriving at the hub (C) — i.e. `N->C`, `E->C`, `S->C`, `W->C` — have all
four turns populated (the hub is degree 4). See `mat.py`'s `_build_transitions()` for the
exact algorithm: it turns the `DEPART_BEARING` table into this table, asserting no turn slot
is ever claimed twice.

## 4. MEASURED vs ASSUMED

**MEASURED:** nothing. This section will move rows out of "assumed" as tape-measure data
comes in — it should not stay this short.

**ASSUMED (current state, 2026-07-24):**

| quantity | assumed value | basis |
|---|---:|---|
| ARC_N_E / ARC_E_S / ARC_S_W / ARC_W_N | 28.825 in each | process guide's pass/fail gates, cross-checked against mat photo |
| SPOKE_N_C / SPOKE_C_S | 12.000 in each | same |
| SPOKE_E_C / SPOKE_C_W | 18.550 in each | same |
| outer perimeter | 115.300 in | sum of the four arcs above |
| N–S via hub | 24.000 in | SPOKE_N_C + SPOKE_C_S |
| E–W via hub | 37.100 in | SPOKE_E_C + SPOKE_C_W |
| implied mat width x height | 37.100 x 24.000 in | rounded-rect model, = E–W via hub x N–S via hub |
| implied corner radius | 4.019 in | derived below, matches config's `_expected_corner_radius: 4.02` |
| BANK_FRAC | 0.7 (0=at E, 1=at S) | guessed from mat photo, not measured |
| JUNCTION_STOP_S, YIELD_WAIT_S, BAND_LEAD_IN | 0.35 s, 0.40 s, 5.0 in | guide defaults, unverified against the physical approach bands |
| COLLISION_DIST | 4.0 in | placeholder pending Maqueen footprint measurement |

### Tier-1 measurement checklist (owed, in priority order)

These are the measurements that change the shortest-path matrix and/or the arc length
directly. Do these first.

1. **N–S along the centre vertical, loop-to-loop.** Expect **24"**. Tape from the point
   where the vertical spoke meets the N loop to where it meets the S loop, through the hub.
2. **W–E along the centre horizontal.** Expect **37.1"**. Same idea, horizontal spoke.
3. **Top-loop→hub and left-loop→hub, separately** (not just the N–S / W–E totals). Expect
   **12" / 18.55"**. This is the one that actually catches an off-centre hub — measurements
   1 and 2 only give you the *sum* of two spokes each, so a hub that's shifted 2" north
   would still pass measurement 1 with N–S = 24" (12+2 and 12−2 still sum to 24) but would
   silently change which routes are shortest. This is the **only** measurement of the four
   that changes the shortest-path matrix on its own.
4. **One quarter arc, N→E, along the white loop.** Expect **28.825"**. Walk a tape (or a
   string, then measure the string) along the curve, not the chord.
5. **Bank parking spot → nearest junction.** Sets `BANK_FRAC`. Right now `BANK_FRAC = 0.7`
   is a guess. Measure from the robot's parked position at the bank to the nearest junction
   node along the E–S arc (edge 1), divide by 28.825", and set `BANK_FRAC` to the fraction
   *from E* (0 = at E, 1 = at S).

### Tier-2 measurement checklist (lower priority, needed before hardware tuning)

6. Approach-band → junction distance (feeds `BAND_LEAD_IN`).
7. Approach-band thickness (blue tape width).
8. White line thickness (affects line-sensor calibration, not geometry).
9. Maqueen footprint length + wheelbase (feeds `COLLISION_DIST` and turn radius planning).

## 5. Internal-consistency check (NOT verification)

`config.py`'s `report()` computes, from the *assumed* arc/spoke lengths alone, what corner
radius a rounded rectangle of width 37.1" and height 24.0" would need to have a perimeter of
115.3":

```
slack  = 2*width + 2*height - perimeter = 2*37.1 + 2*24 - 115.3 = 6.9
radius = slack / (8 - 2*pi)             = 6.9 / 1.716814...      = 4.019 in
```

That radius reproduces the 28.825" quarter arc exactly, by construction of the rounded-rect
model:

```
half top straight   = (width  - 2*radius) / 2 = (37.1 - 8.038) / 2 = 14.531 in
corner quarter-arc   = (pi/2) * radius          = 1.5708 * 4.019    =  6.313 in
half right straight  = (height - 2*radius) / 2 = (24.0  - 8.038) / 2 =  7.981 in
                                                                    ---------
                                                                      28.825 in
```

**This is self-consistency, not verification.** All four numbers (both arcs, both spoke
pairs) came from the same single source (the guide + photo), so of course they satisfy one
geometric identity relating them — that identity is baked into how the guide's numbers were
likely generated in the first place. It tells you the assumed numbers are *internally
coherent*, not that they match the physical mat. Only a tape measure (Tier-1 checklist
above) verifies that.

## 6. Node coordinates are for plotting only

`config/mat_config.json`'s `layout.NODE_XY` gives each node an (x, y) pair, but this is
explicitly documented in the config as "for plotting only" and it is enforced by
convention, not by the type system: **no policy computation anywhere in `sim/` may read
`NODE_XY`.** All distances (`mat.DIST`, `mat.geodesic_distance`) come from edge lengths and
the transition graph, never from Euclidean coordinates. All turn bearings
(`mat.DEPART_BEARING`, `mat.ARRIVE_BEARING`) are exact multiples of 90 degrees by
construction — turn classification is integer arithmetic on a lookup table, with no
floating-point tolerance anywhere in the topology. If a future change makes `NODE_XY` feed
into anything other than `matplotlib` plotting calls, that is a bug.

## 7. Directed-edge numbering and the DEPART_BEARING table

Each of the 8 undirected edges has two directions. The directed-edge id is:

```
de = 2*edge + dir            (dir: 0 = the edge's listed (u, v) order, 1 = reversed)
reverse(de) = de ^ 1
```

So edge 0 (N–E) gives `de=0` for `N->E` and `de=1` for `E->N`; edge 6 (E–C) gives `de=12`
for `E->C` and `de=13` for `C->E`; and so on through `de=15` (`W->C`).

`DEPART_BEARING[de]` is the compass bearing (0 = east, 90 = north, ...) at which directed
edge `de` **leaves its tail node** — for an arc this is the tangent at the node, not the
chord to the far node:

| de | edge | direction | bearing | de | edge | direction | bearing |
|---:|------|-----------|--------:|---:|------|-----------|--------:|
| 0  | N->E | arc  | 0   (east)  | 8  | N->C | spoke | 270 (south) |
| 1  | E->N | arc  | 90  (north) | 9  | C->N | spoke | 90  (north) |
| 2  | E->S | arc  | 270 (south) | 10 | C->S | spoke | 270 (south) |
| 3  | S->E | arc  | 0   (east)  | 11 | S->C | spoke | 90  (north) |
| 4  | S->W | arc  | 180 (west)  | 12 | E->C | spoke | 180 (west)  |
| 5  | W->S | arc  | 270 (south) | 13 | C->E | spoke | 0   (east)  |
| 6  | W->N | arc  | 90  (north) | 14 | C->W | spoke | 180 (west)  |
| 7  | N->W | arc  | 180 (west)  | 15 | W->C | spoke | 0   (east)  |

`ARRIVE_BEARING[de] = (DEPART_BEARING[de ^ 1] + 180) % 360` — travelling `de` and travelling
its reverse are the same physical road walked backwards, so the arrival bearing is just the
reverse edge's departure bearing turned around. A turn at the head of `de` is then
`(DEPART_BEARING[de_out] - ARRIVE_BEARING[de]) % 360`, mapped `0->STRAIGHT, 90->LEFT,
180->UTURN, 270->RIGHT`. This is pure integer/modulo arithmetic; `mat._build_transitions()`
asserts if it ever produces a non-orthogonal (non-multiple-of-90) result, which would mean
the bearing table itself is broken.

**Why not just use the straight-line vector between nodes?** Because the loop edges are
arcs, not chords. The straight-line vector from N to E points south-east — physically,
following the curve from N to E, you *arrive* at E heading south (tangent direction), and
turning further clockwise from there is a RIGHT turn. A chord-based bearing would compute
the N→E direction as roughly a 45°-rotated vector and could misclassify what is physically
a RIGHT turn onto the E–S arc as STRAIGHT, or vice versa. Using the explicit
`DEPART_BEARING`/`ARRIVE_BEARING` tables (fixed at multiples of 90° by how the roads are
laid out) sidesteps this entirely and keeps turn resolution exact.
