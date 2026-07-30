# Scripted-demo frame trace -- THE CONTRACT

`sim/script_sim.py` writes ONE json file, `plots/script_run.json`. The player
export and the gate both read it and neither may reach past it into the sim.
That is the point: robot, sim, player and gate agree about where a road is
because there is exactly one description of it.

A synthetic example lives at `plots/script_run.sample.json` -- same shape, 4
frames, obviously fake numbers. Build against it; the real file drops in later.

    {
      "meta": {
        "total_ms":   71000,        # == robot/script.py TOTAL_MS
        "dt_ms":      50,           # frame period
        "n_frames":   1421,         # == total_ms // dt_ms + 1
        "source":     "robot/script.py",
        "provisional": true         # ALWAYS true: this mat is reconstructed
      },

      "mat": {                      # every polyline is a CENTRELINE, cm,
                                    # origin = hub centre, +x east, +y north
        "outer":   [[x,y], ...],    # closed rim, rounded corners already
                                    #   flattened into points
        "cross_h": [[x,y], ...],    # the STRAIGHT SPINE only, from the west
                                    #   fillet start to the east one: x runs
                                    #   -SPOKE_EC_STRAIGHT .. +SPOKE_EC_STRAIGHT
                                    #   at y = 0. It does NOT reach the rail.
        "cross_v": [[x,y], ...],    # S .. C .. N, rail to rail, straight
        "fillets": [ [[x,y], ...], ...],   # EXACTLY 4 polylines -- see below
        "nodes":   {"C":[x,y], "N":[x,y], "S":[x,y], "E":[x,y], "W":[x,y]},
        "bank":    {"x":.., "y":.., "w":.., "h":..},   # lower-left + size
        "signs":   [ {"x":.., "y":.., "facing_deg":.., "colour":"red",
                      "label":"STOP"} ]
                                    # EXACTLY 4: 2 red STOP, 2 green LIMIT.
                                    # colour is "red" or "green", nothing else.
                                    # facing_deg is the direction the sign FACES
                                    # (0 = east, 90 = north), i.e. the reverse of
                                    # the travel it confronts.
      },

      "roles": ["COP1", "COP2", "ROB1", "ROB2"],   # index == role id

      "steps": [                    # flattened, every role, in role order
        {"role":0, "index":0, "start_ms":0, "ms":714,
         "kind":1, "arg":40, "label":"L1 A1 runup cruise"}
      ],
                                    # kind: 0 HOLD 1 FOLLOW 2 PIVOT 3 CREEP 4 DONE
                                    # arg:  FOLLOW/CREEP -> motor percent
                                    #       PIVOT        -> +1 right, -1 left

      "frames": [                   # ascending t_ms, stride dt_ms exactly
        {"t_ms":0,
         "agents":[                 # ALWAYS 4, in role order
           {"x":.., "y":.., "deg":.., "step":0, "kind":1, "v":14.0}
         ]}
      ]
                                    # deg: heading the NOSE points, 0 = east,
                                    #      90 = north. A real output -- during a
                                    #      PIVOT it must sweep, not snap.
                                    # v:   cm/s along the road, 0 while pivoting
                                    #      or holding.
                                    # step: -1 once the role's script has ended.
    }

## E and W are FILLETED -- the cross road curves into the rail

The horizontal cross road does NOT tee into the rim. It runs straight out to
`(+/-SPOKE_EC_STRAIGHT, 0)` and then splits into TWO quarter arcs of radius
`CORNER_R` that curve away to meet the rail tangentially. A Y, not a T. That is
why the patrol has no pivot at E or W: a cop rounds it by line-following, and
only the hub -- a genuine square four-way -- costs a pivot.

At the east end, with the config's current numbers:

    spine ends            (35, 0)
    north arc   centre    (35, +10)   (35,0) -> (45, +10)    tangent vertical
    south arc   centre    (35, -10)   (35,0) -> (45, -10)    at the rail
    rail sits at x = OUTER_W/2 = 45 = SPOKE_EC_STRAIGHT + CORNER_R

West is the mirror. All four arcs are `FILLET_ARC` long (= pi/2 * CORNER_R),
which is the length the timeline already charges for leg A6.

        rail
         |
     ,---+  <- (45, +10)   north arc
    /    |
  ==     |                 spine ends at (35, 0)
    \    |
     `---+  <- (45, -10)   south arc
         |

`fillets` holds those four polylines, flattened to points, in the order
NE, SE, NW, SW. `nodes.E` and `nodes.W` are the NOMINAL junction centres at
`(+/-OUTER_W/2, 0)` -- no road passes through them and no robot ever occupies
one. Do not draw the spine as if it reached them.

## Rules that are not negotiable

* `t_ms` is `frame_index * dt_ms`, COMPUTED, never accumulated. `t += dt`
  drifts -- 100 steps at 0.2 sums to 19.999999999999996 -- and every timing
  claim in this project rests on that clock being exact.
* Heading sweeps through a pivot. A renderer that draws a robot facing along
  its road at every instant cannot show a turn, and about 11 s of this 71 s
  demo is a robot standing still turning.
* No robot moves further between two frames than `V_FAST * dt` allows.
* The drawn road must match the driven route. The cop's heading sweeps
  through ~90 degrees at E while it follows the fillet; a straight spine drawn
  to the rail would show the robot leaving the road it is following.
* 4 signs. None at the hub. The repo's `stop_sign.SIGN_APPROACHES` puts two at
  the hub and `sim/visualize.py` draws them there; that is the clutter this
  replaces, and it must not be reused.
* Nothing is ever drawn between a cop and a robber -- no line, cone or ring.
  There was one, and it read as one car seeing another. The cops' camera is for
  the stop sign and nothing else.
