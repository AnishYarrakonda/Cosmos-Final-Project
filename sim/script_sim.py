"""Play robot/script.py back over the mat and write plots/script_run.json.

    python3 -m sim.script_sim
    python3 sim/script_sim.py
    python3 sim/script_sim.py --out /tmp/other.json

WHAT THIS IS
------------
The adaptive stack decides; this does not. robot/script.py is a flat table of
(kind, ms, arg) triples -- the whole choreography, generated from
config/mat_config.json -> scripted_demo by sim/gen_script.py -- and this file is
a PLAYBACK ENGINE for it. It reads the table that gets flashed, lays the four
roles out on the mat, integrates them at the robot's own loop period, and emits
one frame trace in the shape docs/script_trace_schema.md fixes.

NO DECISION LOGIC LIVES HERE. The table says what happens and for how long. This
file says only where a road is, what a wheel does when told to turn, what that
costs, and what happens when two bodies end up in the same place. Every route
below is CHOREOGRAPHY read off the step labels in sim/gen_script.py, not a
policy.

THE MAT IS RECONSTRUCTED, NOT MEASURED
--------------------------------------
Everything geometric here is ASSUMED or PROVISIONAL unless config marks it
MEASURED. geometry_warning() below states its provenance in full and every run
prints it. No number produced by this file may be quoted as taped.

THE MAT THIS MODELS IS NOT THE MAT sim/mat.py MODELS. sim/mat.py and the
generated tables in robot/rules.py describe a five-node loop-and-plus in INCHES.
This one is the printed mat, in CENTIMETRES, and its settled shape is
docs/mat_topology_v2.md:

  TWO LOBES SHARING A SPINE, meeting at a CUSP at each end. There is no closed
  lap round the outside. At the east end the NE arc runs (OUTER_W/2, +CORNER_R)
  -> (SPOKE_EC_STRAIGHT, 0) and the SE arc runs (OUTER_W/2, -CORNER_R) ->
  (SPOKE_EC_STRAIGHT, 0); both are tangent to the spine and both END ON THE SAME
  POINT. THE RAIL BETWEEN THOSE TWO TANGENT POINTS DOES NOT EXIST. West is the
  mirror. A car coming south down the right rail cannot continue south through
  E: it is forced to curve west into the spine.

      upper lobe   cusp(+35,0) -> NE arc -> right rail -> top rail -> left rail
                   -> NW arc -> cusp(-35,0) -> spine -> back to (+35,0)
      lower lobe   the mirror, through SE and SW

  Each lobe IS a closed loop, and every route in this file runs a LOBE. The
  vertical road N -- C -- S still crosses the spine at the hub; the hub is still
  the only square four-way and the only place a pivot is paid for. N and S are
  plain tees a car on the rail drives straight through.

  nodes.E and nodes.W at (+-OUTER_W/2, 0) are NOT ON ANY ROAD. They sit in open
  navy where the deleted rail used to be. They are kept as labels and nothing
  may be drawn or driven through them.

Nothing from sim/mat.py is imported and nothing here is reusable there.

HOW A ROBOT MOVES
-----------------
Position is reported as the WHEEL AXIS -- the point a pivot turns about, and the
one honest single point for a body. The sensor bar leads it by
robot.BAR_AHEAD_OF_AXIS along the nose.

  FOLLOW  CLOSED LOOP. The scripted distance drives a CURSOR along the road --
          the line the car is trying to be on. The body chases it: the axis
          moves at the commanded speed toward the cursor point and stops
          BAR_AHEAD_OF_AXIS short of it, which is where the axis sits when the
          bar is on the line. That one rule gives line following, arrival at a
          dead end (the cursor stops, the car rolls up to it and holds), and
          recovery after a pivot that left the car off the line -- with no
          invented constants and never more than v*dt of ground covered.
  CREEP   OPEN LOOP. Blind, straight along the current nose, no steering at all.
          That is what a creep IS on the robot: script_main.apply_step drives
          KIND_CREEP as hal_motors(pct, pct) with the follower not consulted,
          because the bar is already past the line it fired on -- and, for the
          robbers' leg B1, because there is no line under the bar at all until
          they are off the bank.
  PIVOT   In place at turning.PIVOT_RATE_DPS, sign from the step's arg (+1 right
          = clockwise = DECREASING degrees). Zero translation. The heading is a
          real output and it SWEEPS: a renderer handed a heading re-derived from
          the road cannot show any of it.
  HOLD    motors off. DONE: arrested, same thing.

ROBOTS HAVE BODIES
------------------
Each car is an oriented rectangle robot.LEN x robot.WID with
robot.BRACKET_OVERHANG on the nose, carried at the wheel axis and turned by the
heading. Three things follow, and all three are the robot's own behaviour rather
than a sim convenience:

  * THE ULTRASONIC E-STOP IS MODELLED. script_main.check_estop polls the
    ultrasonic every follow.ESTOP_POLL_MS and latches a stop when the reading is
    within follow.ESTOP_CM, releasing at follow.ESTOP_CLEAR_CM. Here the reading
    is the gap from the nose to the nearest other BODY inside a forward corridor
    one robot wide. While latched the wheels are off -- no drive, no pivot --
    exactly as script_main does (it hal_stop()s and `continue`s before
    apply_step).
  * THE SCRIPT CLOCK DOES NOT STOP FOR AN E-STOP. The car loses that time and
    never gets it back. robot/test_script.py enforces this on the robot side and
    nothing here may quietly make the lost ground up.
  * BODIES NEVER INTERPENETRATE. If the integrator can still produce an overlap,
    it is resolved by pushing the bodies APART ALONG THE AXIS THE TWO BODIES
    THEMSELVES DEFINE -- never "backwards along my own direction of travel",
    which is the bug CLAUDE.md records (it is monotone in s, s is direction-
    relative, so it is not monotone in space, and it accelerated a cop through
    the thing it was touching). Separation is moving, so it obeys the same speed
    limit: NO ROBOT EVER MOVES FURTHER IN ONE TICK THAN IT COULD HAVE DRIVEN,
    V_FAST * dt, drive and shove together. Measured every run.

Time is derived from the tick counter, never accumulated: t_ms = i * LOOP_MS
internally, t_ms = i * DT_MS in the trace. `t += dt` drifts -- 100 steps at 0.2
sums to 19.999999999999996 -- and every timing claim in this project rests on
that clock being exact.
"""

import argparse
import json
import math
import os
import sys

if __package__ in (None, ""):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
CONFIG_PATH = os.path.join(ROOT, "config", "mat_config.json")
SCRIPT_PATH = os.path.join(ROOT, "robot", "script.py")
OUT_PATH = os.path.join(ROOT, "plots", "script_run.json")

#: The trace names its own source. The gate keys "is this a real playback?" off
#: this exact string, so it is the file it plays back and nothing else.
SOURCE = "robot/script.py"

ROLE_NAMES = ["COP1", "COP2", "ROB1", "ROB2"]

# ==========================================================================
# CONFIG
# ==========================================================================

def load_cfg():
    """scripted_demo ONLY. Every other section of mat_config.json belongs to
    the adaptive stack, is in inches, and describes a different mat."""
    with open(CONFIG_PATH) as fh:
        return json.load(fh)["scripted_demo"]


def load_table():
    """robot/script.py, exec'd. It has no imports (MakeCode has none), so exec
    IS its import -- the same way robot/test_script.py loads it. This is the
    file that gets pasted into the editor, so it, not the generator, is the
    authority on kind / ms / arg."""
    ns = {}
    with open(SCRIPT_PATH) as fh:
        exec(compile(fh.read(), "robot/script.py", "exec"), ns)
    return ns


def load_labels():
    """Human-readable leg names, from the generator. These never reach the
    robot and nothing physical depends on them -- they exist so the trace can
    say WHICH leg, and so the routes below can be checked against the leg they
    claim to be. If the generator and the flashed table disagree about the step
    count, that is a stale robot/script.py and this refuses to guess."""
    from sim import gen_script
    return gen_script.labels(gen_script._cfg())


# ==========================================================================
# THE FILLET IDENTITIES -- what makes the drawn mat and the driven route
# the same road at E and W
# ==========================================================================

#: Closure tolerances for the two fillet identities below, in cm.
#:
#: SPOKE_EC_STRAIGHT, CORNER_R and OUTER_W are all stored to one decimal, so
#: their identity is exact float arithmetic and needs only float noise room.
#: FILLET_ARC is stored ROUNDED TO THREE DECIMALS (15.708 against a true
#: pi/2 * 10 = 15.70796...), so its identity gets the width of that rounding.
FILLET_CLOSE_EPS_CM = 1e-9
FILLET_ARC_EPS_CM = 5e-4


def assert_fillet_closes(sd):
    """The two identities that make the DRAWN mat and the DRIVEN route the
    same road at E and W. Checked at load, loudly, with the numbers.

    A fillet is a quarter arc of radius CORNER_R tangent to the spine at
    (+-SPOKE_EC_STRAIGHT, 0) and to the rail at (+-OUTER_W/2, +-CORNER_R). For
    that to be true at all:

      (1) SPOKE_EC_STRAIGHT + CORNER_R == OUTER_W / 2
          -- the arc spans exactly CORNER_R in x, so the spine plus one
          radius has to land ON the rail. If it does not, the arc either
          stops short of the rail or crosses it, and the drawing shows a
          road that ends in mid air.

      (2) pi/2 * CORNER_R == FILLET_ARC
          -- FILLET_ARC is the length the timeline CHARGES for the fillet leg.
          If the drawn arc is a different length from the driven one, the cop
          leaves the fillet at the wrong place on every lap and nothing
          downstream says so.

    Both still hold under the cusp topology -- they are what MAKES it a cusp:
    the two arcs at one end are tangent to the same spine at the same point, so
    they meet there and the rail between their far ends is what is missing.

    Neither is enforced anywhere else. Both hold in the config as stored
    (35 + 10 == 45, pi/2 * 10 == 15.708 to the stored precision) and both are
    PROVISIONAL: CORNER_R and SPOKE_EC_STRAIGHT are tape readings off a
    reconstructed mat, and FILLET_ARC is explicitly marked ASSUMED.
    """
    g = sd["geometry"]
    spoke = g["SPOKE_EC_STRAIGHT"]
    r = g["CORNER_R"]
    hw = g["OUTER_W"] / 2.0
    gap = spoke + r - hw
    if abs(gap) > FILLET_CLOSE_EPS_CM:
        raise ValueError(
            "the E/W fillet does not close: SPOKE_EC_STRAIGHT %.4f + CORNER_R "
            "%.4f = %.4f, but the rail is at OUTER_W/2 = %.4f -- off by %+.4f "
            "cm. A quarter arc of radius CORNER_R spans exactly CORNER_R in x, "
            "so the spine must end exactly one radius short of the rail or the "
            "two arcs at that end stop in mid air instead of meeting on a "
            "cusp. Fix config/mat_config.json -> scripted_demo.geometry; do "
            "NOT stretch the spine here, because robot/script.py's fillet leg "
            "was timed from these same numbers." % (spoke, r, spoke + r, hw, gap))
    arc = g["FILLET_ARC"]
    true_arc = math.pi / 2.0 * r
    if abs(true_arc - arc) > FILLET_ARC_EPS_CM:
        raise ValueError(
            "the E/W fillet is not the length the script drives: a quarter arc "
            "of CORNER_R %.4f is %.5f cm long, but FILLET_ARC is stored as "
            "%.5f cm -- off by %+.5f cm. gen_script charges the fillet leg the "
            "stored value, so the drawn arc and the driven one would be "
            "different roads. Fix config/mat_config.json -> "
            "scripted_demo.geometry."
            % (r, true_arc, arc, true_arc - arc))


def approach_overdrive(sd, table, labels):
    """How far the script drives from the corner-arc exit to the hub, against
    how long that road actually is. Returns (scripted, drawn) in cm, or None if
    the legs cannot be found by label.

    READ OFF THE FLASHED TABLE BY LABEL, never recomputed from the generator's
    own formula. The durations are the generator's business and are being
    re-derived; the only honest answer to "how far does the cop actually drive"
    is ms * cm/s for the legs that are in the file that gets pasted.

    The road: the corner arc drops the cop onto the rail at (OUTER_W/2,
    OUTER_H/2 - CORNER_R), the fillet leaves the rail again at (OUTER_W/2,
    CORNER_R), and the spine runs from the cusp to the hub. So

        drawn = (short_half - CORNER_R) + FILLET_ARC + SPOKE_EC_STRAIGHT

    and any excess is CORNER_R being spent twice, which used to be exactly the
    failure: every cop overran the hub by 10 cm on every lap and the four-way
    meet closed to 0.3 cm, which is not a meet, it is a collision nothing was
    modelling.
    """
    g = sd["geometry"]
    short_half = g["OUTER_H"] / 2.0 - g["CORNER_R"]
    drawn = (short_half - g["CORNER_R"]) + g["FILLET_ARC"] + g["SPOKE_EC_STRAIGHT"]

    pct_v = _pct_to_v(sd)
    want = ("A4", "A6", "A7")
    got = {}
    for i in range(table["step_count"](0)):
        lab = labels[0][i]
        if not lab.startswith("L1 "):
            continue
        k = table["step_kind"](0, i)
        if k not in (table["KIND_FOLLOW"], table["KIND_CREEP"]):
            continue
        for tag in want:
            if (" " + tag + " ") in lab:
                v = pct_v.get(table["step_arg"](0, i))
                if v is None:
                    return None
                got[tag] = got.get(tag, 0.0) + v * table["step_ms"](0, i) / 1000.0
    if len(got) != len(want):
        return None
    return sum(got.values()), drawn


def _pct_to_v(sd):
    sp = sd["speeds"]
    return {sp["PCT_STOP"]: sp["V_STOP"], sp["PCT_SLOW"]: sp["V_SLOW"],
            sp["PCT_CRUISE"]: sp["V_CRUISE"], sp["PCT_FAST"]: sp["V_FAST"]}


def geometry_warning(sd, table=None, labels=None):
    """Everything about this mat that must never be quoted as measured. Printed
    AND carried in meta, so a reader who never sees this terminal still gets
    it."""
    g = sd["geometry"]
    hw = g["OUTER_W"] / 2.0
    r = g["CORNER_R"]
    over = None
    if table is not None and labels is not None:
        over = approach_overdrive(sd, table, labels)

    parts = [
        "PROVISIONAL GEOMETRY -- RECONSTRUCTED, NOT MEASURED, and this playback "
        "uses the STORED numbers whatever they are, because every duration in "
        "robot/script.py was computed from them and the robot is going to run "
        "those durations; a sim that drew a different mat would stop measuring "
        "the thing that gets flashed. Nothing here edits the config.",

        "(1) TOPOLOGY. docs/mat_topology_v2.md, confirmed by the operator on "
        "2026-07-30 against a photograph of the PRINTED mat: the mat is TWO "
        "ROUNDED-RECTANGLE LOBES SHARING THE HORIZONTAL SPINE, meeting at a "
        "CUSP at each end. The rail from (%.1f, %.1f) to (%.1f, %.1f) DOES NOT "
        "EXIST, and neither does its mirror at x = %.1f. THE RIM IS THEREFORE "
        "NOT A LAP: there is no closed circuit round the outside, and every "
        "route in this file runs a LOBE instead. A route that drove straight "
        "through E or W would be driving over navy. track.png is NOT the "
        "printed mat -- it tees square at N and E with no fillet anywhere -- so "
        "no geometry may be measured off it. The fillet radius is the "
        "operator's %.1f cm and the arc length their %.3f cm; both are ASSUMED."
        % (hw, -r, hw, r, -hw, r, g["FILLET_ARC"]),

        "(2) OUTER_W is stored as %.3f cm. It was 101.400, DERIVED as 2 * "
        "(SPOKE_EC_STRAIGHT %.3f + FILLET_ARC %.3f), which added an ARC LENGTH "
        "to a straight as if both were x-extents -- a quarter arc of radius "
        "CORNER_R %.3f spans only %.3f cm in x. config now records that as "
        "RESOLVED to %.3f; treat the resolution as provisional too, since it "
        "rests on a photograph and one tape reading. The old value was wrong by "
        "11.4 cm and it set the lap time."
        % (g["OUTER_W"], g["SPOKE_EC_STRAIGHT"], g["FILLET_ARC"], r, r,
           g["OUTER_W"]),
    ]

    if over is None:
        parts.append(
            "(3) The corner-exit-to-hub arithmetic could NOT be checked: the "
            "legs it is read from could not be found by label in the flashed "
            "table. If the generator has renamed them, re-point "
            "approach_overdrive() at the new names -- do not delete the check, "
            "it is the one that caught CORNER_R being spent twice.")
    else:
        scripted, drawn = over
        parts.append(
            "(3) The corner-exit-to-hub check, read off the FLASHED table by "
            "leg label: the script drives %.3f cm from where the corner arc "
            "drops the cop onto the rail to the hub, and that road is %.3f cm "
            "long -- %s. %s"
            % (scripted, drawn,
               "they agree to %.3f cm" % abs(scripted - drawn)
               if abs(scripted - drawn) < 0.01 else
               "an OVER-DRIVE OF %+.3f cm on every lap" % (scripted - drawn),
               "This is the number that used to be CORNER_R, spent once in the "
               "approach leg and again inside the fillet leg."))

    parts.append(
        "(4) robot_tuning values marked UNCALIBRATED are guesses, the bank's "
        "north gap is untaped, and this sim models NO line-following lateral "
        "error, NO wheel slip, NO battery sag and NO radio loss. It models "
        "bodies, the ultrasonic e-stop and contact, because those change where "
        "a car ends up; it does not model the things that would only add noise "
        "of an invented magnitude.")

    return "  ".join(parts)


# ==========================================================================
# CURVES -- a road is a straight or a circular arc, and nothing else
# ==========================================================================

def _wrap180(a):
    return (a + 180.0) % 360.0 - 180.0


class Line(object):
    def __init__(self, p0, p1):
        self.x0, self.y0 = float(p0[0]), float(p0[1])
        self.x1, self.y1 = float(p1[0]), float(p1[1])
        dx, dy = self.x1 - self.x0, self.y1 - self.y0
        self.length = math.hypot(dx, dy)
        self.deg = math.degrees(math.atan2(dy, dx))
        self.ux = dx / self.length if self.length else 0.0
        self.uy = dy / self.length if self.length else 0.0

    def point(self, s):
        return (self.x0 + self.ux * s, self.y0 + self.uy * s)

    def heading(self, _s):
        return self.deg

    def project(self, x, y):
        t = (x - self.x0) * self.ux + (y - self.y0) * self.uy
        return max(0.0, min(self.length, t))

    def sub(self, s0, s1):
        return Line(self.point(s0), self.point(s1))

    def reversed(self):
        return Line((self.x1, self.y1), (self.x0, self.y0))


class Arc(object):
    """Centre, radius, start angle, signed sweep. Positive sweep is counter-
    clockwise. The tangent is the radius rotated a quarter turn the way the
    sweep goes, which is the only place the sign ever matters."""

    def __init__(self, centre, r, a0_deg, sweep_deg):
        self.cx, self.cy = float(centre[0]), float(centre[1])
        self.r = float(r)
        self.a0 = float(a0_deg)
        self.sweep = float(sweep_deg)
        self.length = abs(math.radians(self.sweep)) * self.r

    def _ang(self, s):
        f = 0.0 if self.length <= 0.0 else s / self.length
        return self.a0 + self.sweep * f

    def point(self, s):
        a = math.radians(self._ang(s))
        return (self.cx + self.r * math.cos(a), self.cy + self.r * math.sin(a))

    def heading(self, s):
        return self._ang(s) + (90.0 if self.sweep >= 0.0 else -90.0)

    def project(self, x, y):
        a = math.degrees(math.atan2(y - self.cy, x - self.cx))
        d = _wrap180(a - self.a0)
        if self.sweep >= 0.0:
            if d < 0.0:
                d += 360.0
            s = self.r * math.radians(min(d, self.sweep))
        else:
            if d > 0.0:
                d -= 360.0
            s = self.r * math.radians(max(d, self.sweep))
            s = -s
        return max(0.0, min(self.length, s))

    def sub(self, s0, s1):
        return Arc((self.cx, self.cy), self.r, self._ang(s0),
                   self._ang(s1) - self._ang(s0))

    def reversed(self):
        return Arc((self.cx, self.cy), self.r, self._ang(self.length), -self.sweep)


class Path(object):
    """A chain of curves that a car can line-follow end to end without turning
    in place. Two chained curves MUST be tangent-continuous: anything else is a
    corner, and a corner needs either a fillet or a pivot step to get round."""

    #: Tangent continuity, degrees. Not a physical tolerance -- both sides come
    #: from the same floats -- it exists so float noise is not called a corner.
    JOIN_EPS_DEG = 1e-6

    def __init__(self, pieces, name="", check=True):
        self.pieces = [p for p in pieces if p.length > 1e-12]
        self.name = name
        #: Which lobe this run is on and which way round, when it is a lobe run.
        #: A u-turn RETRACES -- same lobe, same point, other direction -- so the
        #: route after one is derived from these two, not chosen.
        self.lobe = None
        self.dirn = 0
        self.cum = [0.0]
        for p in self.pieces:
            self.cum.append(self.cum[-1] + p.length)
        self.length = self.cum[-1]
        if check:
            for i in range(len(self.pieces) - 1):
                self._check_join(self.pieces[i], self.pieces[i + 1], i, i + 1)

    def _check_join(self, a, b, ia, ib):
        pa = a.point(a.length)
        pb = b.point(0.0)
        gap = math.hypot(pa[0] - pb[0], pa[1] - pb[1])
        kink = abs(_wrap180(b.heading(0.0) - a.heading(a.length)))
        if gap > 1e-6 or kink > self.JOIN_EPS_DEG:
            raise ValueError(
                "%s: pieces %s/%s do not join smoothly (gap %.6f cm, kink "
                "%.6f deg). A car on a line cannot get round that without a "
                "pivot." % (self.name, ia, ib, gap, kink))

    def check_closed(self):
        """A lobe is a LOOP: its last piece must run tangent-continuously into
        its first. That is the whole claim of docs/mat_topology_v2.md -- each
        lobe is closed even though the rim is not -- so it is asserted, not
        assumed."""
        if len(self.pieces) < 2:
            return
        self._check_join(self.pieces[-1], self.pieces[0], "last", "first")

    def _locate(self, s):
        s = max(0.0, min(self.length, s))
        lo, hi = 0, len(self.pieces) - 1
        while lo < hi:
            mid = (lo + hi) // 2
            if s > self.cum[mid + 1]:
                lo = mid + 1
            else:
                hi = mid
        return lo, s - self.cum[lo]

    def point(self, s):
        i, ss = self._locate(s)
        return self.pieces[i].point(ss)

    def heading(self, s):
        i, ss = self._locate(s)
        return self.pieces[i].heading(ss)

    def project(self, x, y):
        best_s, best_d = 0.0, float("inf")
        for i, p in enumerate(self.pieces):
            ss = p.project(x, y)
            px, py = p.point(ss)
            d = math.hypot(px - x, py - y)
            if d < best_d:
                best_d, best_s = d, self.cum[i] + ss
        return best_s, best_d


def nearest_on(pieces, x, y):
    """Distance from (x, y) to the nearest point on any of `pieces`."""
    best = float("inf")
    for p in pieces:
        ss = p.project(x, y)
        px, py = p.point(ss)
        d = math.hypot(px - x, py - y)
        if d < best:
            best = d
    return best


# ==========================================================================
# THE MAT
# ==========================================================================

class Mat(object):
    """The reconstructed mat, in cm, origin = hub centre, +x east, +y north.

    TWO LOBES SHARING THE SPINE (docs/mat_topology_v2.md). Built once from
    config; the only arithmetic is halving and subtracting the corner radius.

    Each lobe is stored as a CLOSED Path in clockwise order, with s = 0 at the
    cusp the spine is driven AWAY from:

        UPPER   s=0 at (+SPOKE_EC_STRAIGHT, 0) heading WEST
                spine -> NW fillet -> left rail -> NW corner -> top rail
                      -> NE corner -> right rail -> NE fillet -> back to s=0
        LOWER   s=0 at (-SPOKE_EC_STRAIGHT, 0) heading EAST
                spine -> SE fillet -> right rail -> SE corner -> bottom rail
                      -> SW corner -> left rail -> SW fillet -> back to s=0

    The two lobes share the spine's GEOMETRY and not its direction: clockwise on
    the upper lobe drives the spine west, clockwise on the lower lobe drives it
    east. That is what "sharing the spine" means for a car, and it is why the
    cusp is a Y and not a crossing -- a car arriving at (+35, 0) from the east
    has come off one of the two fillets and leaves along the spine; a car
    arriving from the west along the spine must take one of them.
    """

    #: Lobe selectors. +1 is north of the spine, -1 is south of it.
    UPPER = +1
    LOWER = -1

    #: Pieces 2..6 of a lobe are its RIM RUN -- everything between the two
    #: fillet tangent points, i.e. the part of the outer rim that still exists
    #: at that end of the mat. Pieces 0, 1 and 7 are the spine and the two
    #: fillets, which are not rim.
    RIM_SLICE = (2, 7)

    def __init__(self, sd):
        assert_fillet_closes(sd)
        g = sd["geometry"]
        self.hw = g["OUTER_W"] / 2.0
        self.hh = g["OUTER_H"] / 2.0
        self.r = g["CORNER_R"]
        self.lh = self.hw - self.r            # half the long straight
        self.sh = self.hh - self.r            # half the short straight
        #: Half the horizontal road's STRAIGHT SPINE -- where the fillets take
        #: over, and where the cusp is. assert_fillet_closes() has just pinned
        #: it equal to self.lh (SPOKE_EC_STRAIGHT + CORNER_R == OUTER_W/2).
        self.spoke = g["SPOKE_EC_STRAIGHT"]
        self.nodes = sd["nodes"]

        hw, hh, r, lh, sh = self.hw, self.hh, self.r, self.lh, self.sh

        # ---- the two lobes, clockwise ------------------------------------
        # NOTE what is NOT here: any piece with |x| == hw and |y| < r. That is
        # the deleted rail, at both ends. Nothing is drawn or driven there and
        # nothing may be added that is.
        self.lobes = {}
        self.lobes[self.UPPER] = Path([
            Line((lh, 0.0), (-lh, 0.0)),        # 0 spine, westbound
            self.fillet(+1, -1, False),         # 1 NW fillet -> (-hw, +r)
            Line((-hw, r), (-hw, sh)),          # 2 left rail, north
            Arc((-lh, sh), r, 180.0, -90.0),    # 3 NW corner -> (-lh, hh)
            Line((-lh, hh), (lh, hh)),          # 4 top rail, east
            Arc((lh, sh), r, 90.0, -90.0),      # 5 NE corner -> (hw, sh)
            Line((hw, sh), (hw, r)),            # 6 right rail, south
            self.fillet(+1, +1, True),          # 7 NE fillet -> (lh, 0) CUSP
        ], "upper lobe")
        self.lobes[self.LOWER] = Path([
            Line((-lh, 0.0), (lh, 0.0)),        # 0 spine, eastbound
            self.fillet(-1, +1, False),         # 1 SE fillet -> (hw, -r)
            Line((hw, -r), (hw, -sh)),          # 2 right rail, south
            Arc((lh, -sh), r, 0.0, -90.0),      # 3 SE corner -> (lh, -hh)
            Line((lh, -hh), (-lh, -hh)),        # 4 bottom rail, west
            Arc((-lh, -sh), r, -90.0, -90.0),   # 5 SW corner -> (-hw, -sh)
            Line((-hw, -sh), (-hw, -r)),        # 6 left rail, north
            self.fillet(-1, -1, True),          # 7 SW fillet -> (-lh, 0) CUSP
        ], "lower lobe")
        for loop in self.lobes.values():
            loop.check_closed()
        self.lobe_len = self.lobes[self.UPPER].length
        if abs(self.lobes[self.LOWER].length - self.lobe_len) > 1e-9:
            raise ValueError("the two lobes are not the same length; the mat is "
                             "supposed to be symmetric about the spine")

        # ---- the rim runs, for drawing -----------------------------------
        # Two OPEN polylines, each terminating on a fillet tangent point. This
        # is `mat.outer` in the trace and it is no longer one closed loop.
        a, b = self.RIM_SLICE
        self.rim_runs = [list(self.lobes[self.UPPER].pieces[a:b]),
                         list(self.lobes[self.LOWER].pieces[a:b])]

        # ---- the vertical road, and the whole drawn network --------------
        self.cross_v = self.vertical(-hh, hh)
        #: Every curve that is DRAWN, so "how far is this robot from a road"
        #: has one answer and it is the picture's answer. The two spine pieces
        #: are the same road driven opposite ways; harmless in a min().
        self.network = (list(self.lobes[self.UPPER].pieces)
                        + list(self.lobes[self.LOWER].pieces)
                        + [self.cross_v])

        # ---- landmarks, projected rather than counted --------------------
        self.at_N = self.lobe_coord(self.UPPER, 0.0, hh)
        self.at_S = self.lobe_coord(self.LOWER, 0.0, -hh)
        #: Where a rounded N/S tee corner rejoins its rail, CORNER_R along it.
        #: There are two at each tee, one per way round, and which one a route
        #: uses is decided by the heading the pivot left the car on.
        self.at_N_tee_e = self.lobe_coord(self.UPPER, r, hh)     # ( +r, +hh)
        self.at_S_tee_w = self.lobe_coord(self.LOWER, -r, -hh)   # ( -r, -hh)
        self.at_S_tee_e = self.lobe_coord(self.LOWER, r, -hh)    # ( +r, -hh)
        #: The far cusp, measured along the lobe: the spine is piece 0, so its
        #: far end is where the first fillet begins.
        self.cusp_far = self.lobes[self.UPPER].cum[1]
        for lobe, s, want in ((self.UPPER, self.at_N, (0.0, hh)),
                              (self.LOWER, self.at_S, (0.0, -hh))):
            px, py = self.lobes[lobe].point(s)
            if math.hypot(px - want[0], py - want[1]) > 1e-6:
                raise ValueError("landmark projection missed by more than float "
                                 "noise; the lobe is not built the way the "
                                 "routes below assume")

    # -- lobe traversal -----------------------------------------------------

    def lobe_coord(self, lobe, x, y):
        s, _d = self.lobes[lobe].project(x, y)
        return s

    def lobe_pieces(self, lobe, start, direction, length):
        """The stretch of `lobe` from arc-length `start`, `direction` +1
        clockwise / -1 counter-clockwise, for `length` cm. Wraps as many times
        as asked: a robber running flat out covers more than one lobe."""
        loop = self.lobes[lobe]
        total = loop.length
        out = []
        pos = start % total
        left = length
        guard = 0
        while left > 1e-9:
            guard += 1
            if guard > 4000:
                raise ValueError("lobe_pieces: runaway")
            if direction > 0:
                i, ss = loop._locate(pos)
                piece = loop.pieces[i]
                take = min(left, piece.length - ss)
                if take > 1e-9:
                    out.append(piece.sub(ss, ss + take))
                    left -= take
                pos = (pos + max(take, 1e-9)) % total
            else:
                i, ss = loop._locate(pos if pos > 1e-9 else total)
                piece = loop.pieces[i]
                take = min(left, ss)
                if take > 1e-9:
                    out.append(piece.sub(ss - take, ss).reversed())
                    left -= take
                pos = (pos - max(take, 1e-9)) % total
        return out

    def lobe_path(self, lobe, start, direction, length, name, lead=None):
        """A lobe run as a Path, optionally behind a lead-in chain (the vertical
        road out of the hub, a rounded tee corner). The Path remembers which
        lobe it is on and which way round, so a u-turn can retrace it."""
        pieces = list(lead or []) + self.lobe_pieces(lobe, start, direction, length)
        p = Path(pieces, name)
        p.lobe = lobe
        p.dirn = 1 if direction > 0 else -1
        return p

    def run_to_far_cusp(self, lobe, start):
        """How far it is, clockwise, from `start` to the cusp at the far end of
        the spine -- the point where the road forks and nothing in the table
        says which way. Every patrol lap segment ends there."""
        return (self.cusp_far - start) % self.lobe_len

    # -- the roads ----------------------------------------------------------

    def fillet(self, ns, ew, into_hub):
        """One of the four fillets, as a quarter arc of radius CORNER_R tangent
        to a rail and to the spine.

        ns  +1 north half, -1 south half.   ew  +1 east end, -1 west end.
        into_hub True  -> rail to CUSP (a car turning in off the rim)
                 False -> CUSP to rail (a car running out onto the rim)

        It meets the rail at (+-hw, +-CORNER_R) and the spine at (+-lh, 0), so
        it never touches the E/W NODES at (+-hw, 0) at all. Those nodes are
        where config's 1-D arithmetic puts a junction; there is no junction and
        no road there -- the two arcs at each end meet each other on the cusp
        and the rail between their far ends is deleted.
        """
        c = (ew * self.lh, ns * self.r)
        a_rim = 0.0 if ew > 0 else 180.0            # rail tangent point
        a_road = -90.0 if ns > 0 else 90.0          # spine tangent point (CUSP)
        if into_hub:
            a0, a1 = a_rim, a_road
        else:
            a0, a1 = a_road, a_rim
        sweep = _wrap180(a1 - a0)
        if abs(abs(sweep) - 90.0) > 1e-9:
            raise ValueError("fillet is not a quarter arc")
        return Arc(c, self.r, a0, sweep)

    def horizontal(self, x0, x1):
        return Line((x0, 0.0), (x1, 0.0))

    def vertical(self, y0, y1):
        return Line((0.0, y0), (0.0, y1))

    def tee_corner(self, node, from_deg, to_deg):
        """A rounded corner at N or S, radius CORNER_R.

        N and S are SQUARE tees on the mat -- there is no fillet there, and a
        car running the rail drives straight through one. Every turn AT one
        costs a pivot. Where the script budgets that pivot the route hands over
        at it and this is not used. Where it does not -- the coarse pursuit
        legs, and the lead-out from the new hub start if the timeline has not
        grown a lead-in leg yet -- a square corner would snap the nose through
        ninety degrees in one frame, which is exactly the thing the trace exists
        to not do, so the sim rounds it. IT IS AN APPROXIMATION, it is reported
        as one, and on the mat each one costs JUNCTION_BRAKE_MS + TURN_90_MS
        that the timeline has not paid for.
        """
        nx, ny = node
        fx, fy = math.cos(math.radians(from_deg)), math.sin(math.radians(from_deg))
        tx, ty = math.cos(math.radians(to_deg)), math.sin(math.radians(to_deg))
        cross = fx * ty - fy * tx                    # +1 left turn, -1 right
        side = 1.0 if cross > 0 else -1.0
        inx, iny = -fy * side, fx * side
        cx = nx - fx * self.r + inx * self.r
        cy = ny - fy * self.r + iny * self.r
        a0 = math.degrees(math.atan2((ny - fy * self.r) - cy,
                                     (nx - fx * self.r) - cx))
        return Arc((cx, cy), self.r, a0, 90.0 * side)

    # -- the deleted rail, as a measurement -------------------------------

    def deleted_rail_gap(self, x, y):
        """Distance from (x, y) to the nearest point of the rail that DOES NOT
        EXIST -- the two segments x = +-OUTER_W/2, |y| <= CORNER_R.

        This is the direct test of the whole change. off-network distance alone
        does not catch it: a car sitting at (45, 0), in the middle of the
        deleted rail, is only 4.1 cm from the NE fillet, which reads like a
        follower converging. Its distance to the ghost rail is 0.
        """
        best = float("inf")
        for sx in (+1.0, -1.0):
            d = _seg_dist(x, y, sx * self.hw, -self.r, sx * self.hw, self.r)
            if d < best:
                best = d
        return best


def _seg_dist(px, py, x0, y0, x1, y1):
    dx, dy = x1 - x0, y1 - y0
    L2 = dx * dx + dy * dy
    if L2 <= 0.0:
        return math.hypot(px - x0, py - y0)
    t = ((px - x0) * dx + (py - y0) * dy) / L2
    t = max(0.0, min(1.0, t))
    return math.hypot(px - (x0 + t * dx), py - (y0 + t * dy))


# ==========================================================================
# BODIES -- oriented rectangles, contact, and the ultrasonic
# ==========================================================================

def footprint(x, y, deg, nose, tail, half_w):
    """A robot's four corners in the mat frame, from its wheel axis and
    heading. Oriented by the heading, NOT axis-aligned: a car at 45 degrees on
    a fillet does not occupy an axis-aligned box and pretending it does would
    invent contacts that are not there and miss ones that are."""
    a = math.radians(deg)
    ux, uy = math.cos(a), math.sin(a)
    lx, ly = -uy, ux
    out = []
    for along, across in ((nose, half_w), (nose, -half_w),
                          (-tail, -half_w), (-tail, half_w)):
        out.append((x + along * ux + across * lx, y + along * uy + across * ly))
    return out


def _project_poly(poly, ax, ay):
    lo = hi = poly[0][0] * ax + poly[0][1] * ay
    for px, py in poly[1:]:
        d = px * ax + py * ay
        if d < lo:
            lo = d
        if d > hi:
            hi = d
    return lo, hi


#: Below this, two bodies are TOUCHING, not overlapping. Both sides come out of
#: the same floats, so this is float noise room and not a physical tolerance --
#: without it, two cars resting against each other report a 1e-16 cm overlap
#: forever and the separator jitters them apart one float at a time.
CONTACT_EPS_CM = 1e-9


def overlap_mtv(pa, pb):
    """Separating-axis test for two convex polygons.

    Returns (ux, uy, depth): the SHORTEST push that separates them, as a unit
    direction that body B must move in and a distance. None if they are already
    apart. The direction comes from the two BODIES' own edges and nothing else
    -- not from either car's direction of travel, which is the CLAUDE.md bug
    ("Contacts are resolved in the ROAD's frame, never in `s`"): backwards along
    my own heading is monotone in s and s is direction-relative, so it is not
    monotone in space, and a cop shoved that way accelerated through the corpse
    it was touching and out the far side.
    """
    best = None
    for poly in (pa, pb):
        n = len(poly)
        for i in range(n):
            x0, y0 = poly[i]
            x1, y1 = poly[(i + 1) % n]
            ex, ey = x1 - x0, y1 - y0
            L = math.hypot(ex, ey)
            if L < 1e-12:
                continue
            ax, ay = -ey / L, ex / L
            amin, amax = _project_poly(pa, ax, ay)
            bmin, bmax = _project_poly(pb, ax, ay)
            if amax <= bmin + CONTACT_EPS_CM or bmax <= amin + CONTACT_EPS_CM:
                return None
            d1 = amax - bmin           # push B along +axis
            d2 = bmax - amin           # push B along -axis
            if d1 < d2:
                cand = (ax, ay, d1)
            else:
                cand = (-ax, -ay, d2)
            if best is None or cand[2] < best[2]:
                best = cand
    return best


def _clip_beam(pts, half, nose):
    """Sutherland-Hodgman clip of a convex polygon to the ultrasonic's beam, in
    the sensing robot's own frame: (along, across) with along measured from the
    wheel axis up the nose.

    THREE half-planes, and the third is not optional:

        across <=  half      the corridor is one robot wide
        across >= -half
        along  >=  nose      IT IS IN FRONT. An ultrasonic on the nose cannot
                             see the car parked behind it, and without this
                             plane the two cops -- who start back to back
                             precisely so they drive APART -- each latch an
                             e-stop on the other at t=0 and the whole demo
                             stands still for 71 seconds. (It did.)

    Exact for a rectangle at an angle, which an axis-aligned box test is not.
    """
    poly = list(pts)
    for ax, ay, c in ((0.0, -1.0, half), (0.0, 1.0, half), (1.0, 0.0, -nose)):
        src, poly = poly, []
        if not src:
            return []
        n = len(src)
        for i in range(n):
            cur = src[i]
            nxt = src[(i + 1) % n]
            dc = ax * cur[0] + ay * cur[1] + c
            dn = ax * nxt[0] + ay * nxt[1] + c
            if dc >= 0.0:
                poly.append(cur)
            if (dc > 0.0) != (dn > 0.0):
                t = dc / (dc - dn)
                poly.append((cur[0] + t * (nxt[0] - cur[0]),
                             cur[1] + t * (nxt[1] - cur[1])))
    return poly


# ==========================================================================
# ROUTES -- choreography, read off the step labels. Not decisions.
# ==========================================================================

class Lazy(object):
    """A segment that cannot be built until the run reaches it -- the u-turn,
    which starts wherever the car is standing when the table says to turn."""

    def __init__(self, fn, note):
        self.fn = fn
        self.note = note


#: The label fragment that names a cop's first patrol leg. Used to ask whether
#: the flashed table budgets a PIVOT before it -- i.e. whether the timeline has
#: grown the lead-in that the new hub start needs. A label is the only stable
#: name a step has; indices move every time the timeline is re-derived.
FIRST_PATROL_LEG = "A1 runup"


def lead_in_pivots(table, labels, role):
    """1 if the table turns this cop onto its rail with a PIVOT before its first
    patrol leg, 0 if it does not.

    The cops now START AT THE HUB, back to back, so the first thing either does
    is drive out the vertical road and turn onto its rail. That turn is a
    junction turn and on the mat it costs a pivot. If the generator has budgeted
    one, the route hands over at it like any other. If it has not, the sim has
    to round the corner at N or S inside the first FOLLOW leg and say so.
    """
    for i in range(table["step_count"](role)):
        if FIRST_PATROL_LEG in labels[role][i]:
            return 0
        if table["step_kind"](role, i) == table["KIND_PIVOT"]:
            return 1
    return 0


def build_routes(mat, sd, table, labels):
    """One ordered list of segments per role. Segment 0 is where the role
    starts; each PIVOT step in the table hands over to the next one, so
    len(segments) - 1 MUST equal the role's pivot count. That equality is
    asserted at load: it is the check that the routes here still describe the
    table that is actually flashed.

    EVERY ROUTE RUNS A LOBE. There is no rim lap to run any more, and a route
    that drove straight through E or W would be driving over navy.
    """
    hh, sh = mat.hh, mat.sh
    U, D = Mat.UPPER, Mat.LOWER
    L = mat.lobe_len
    #: Enough road for any leg the table can ask for, with slack. A robber runs
    #: about 1.8 lobes; three is head-room, not a decision.
    LONG = 3.0 * L
    routes = {}

    # ---- COP1 -----------------------------------------------------------
    # NEW START: axis on the vertical road NORTH of the origin, nose NORTH,
    # back to back with COP2. So the first thing it does is drive OUT to N and
    # turn right onto the top rail -- clockwise, as the patrol always is.
    #
    # Then the circuit, which is unchanged in shape and is a run round the
    # UPPER LOBE: N -> top rail east -> NE corner -> right rail south -> NE
    # FILLET (no pivot: it is a curve the car line-follows) -> spine west
    # through the hub. It ends at the WEST CUSP, because past that the road
    # forks into the NW fillet and the lower lobe's SW fillet and NOTHING IN
    # THE TABLE SAYS WHICH -- a cop whose timing overshoots the hub rolls on
    # down the spine and stops at the fork rather than being sent somewhere by
    # this file.
    lap_from_N = mat.run_to_far_cusp(U, mat.at_N)
    lap_from_N_tee = mat.run_to_far_cusp(U, mat.at_N_tee_e)
    lap_from_S = mat.run_to_far_cusp(D, mat.at_S)
    lap_from_S_tee = mat.run_to_far_cusp(D, mat.at_S_tee_w)

    def cop1_lap(tag):
        return mat.lobe_path(U, mat.at_N, +1, lap_from_N, "COP1 " + tag)

    def cop2_lap(tag, run_on):
        # After [BREAK OFF] cop 2 has NO pivot left in the table: it keeps
        # going east off the spine, takes the SE FILLET onto the rim
        # southbound -- with the patrol direction, closing from behind -- and
        # stays on the LOWER LOBE to the end. That is not a special case any
        # more, it is the same clockwise run carried on past the cusp.
        run = lap_from_S + (LONG if run_on else 0.0)
        return mat.lobe_path(D, mat.at_S, +1, run, "COP2 " + tag)

    lead1 = lead_in_pivots(table, labels, 0)
    lead2 = lead_in_pivots(table, labels, 1)

    if lead1:
        cop1_start = [Path([mat.vertical(-hh, hh)], "COP1 A0 hub -> N")]
        cop1_first_lap = [cop1_lap("L1 upper lobe clockwise from N")]
    else:
        # No pivot budgeted between the start and the first patrol leg, so the
        # turn onto the top rail happens inside a FOLLOW and the sim rounds it.
        cop1_start = [mat.lobe_path(
            U, mat.at_N_tee_e, +1, lap_from_N_tee,
            "COP1 L1 hub -> N -> (rounded tee) -> upper lobe clockwise",
            lead=[mat.vertical(-hh, hh), mat.tee_corner((0.0, hh), 90.0, 0.0)])]
        cop1_first_lap = []

    cop1_pursuit_south = mat.lobe_path(
        D, mat.at_S_tee_e, -1, LONG,
        "COP1 P2 hub -> S -> (rounded tee) -> lower lobe counter-clockwise",
        # south down the vertical road, then LEFT at S onto the bottom rail
        # eastbound -- against the patrol direction, which is what "meet ROB 1
        # head-on" means once the robbers are running the lower lobe.
        lead=[mat.vertical(0.0, -sh), mat.tee_corner((0.0, -hh), 270.0, 0.0)])

    def cop1_after_uturn(state):
        """P4 u-turns; P5 runs on from wherever that left it.

        A U-TURN DOES NOT CHOOSE A ROAD. It puts the car back on the one it just
        drove, facing the other way, so the route after it is the SAME LOBE at
        the SAME point with the direction reversed -- retracing. That is what
        resolves the Y at the cusp too: a car that reached the spine off the SE
        fillet and turns round leaves by the SE fillet, because that is the road
        behind it. Nothing here prefers a corner or a robber.
        """
        seg = state.seg
        lobe = getattr(seg, "lobe", None)
        dirn = getattr(seg, "dirn", 0)
        if lobe is None or dirn == 0:
            raise ValueError(
                "the u-turn fired on a segment that is not a lobe run, so there "
                "is nothing to retrace. The pursuit routes in sim/script_sim.py "
                "need re-deriving against the timeline as it now stands.")
        s, d = mat.lobes[lobe].project(state.x, state.y)
        if d > sd["robot"]["LEN"]:
            raise ValueError(
                "the u-turn fired %.1f cm off the lobe it was following, which "
                "is further than a robot is long. The car is not where the "
                "route thinks it is and retracing would draw a road it never "
                "drove; re-derive the pursuit legs." % d)
        return mat.lobe_path(lobe, s, -dirn, LONG,
                             "COP1 P5 retrace: same lobe, other way round")

    routes[0] = (cop1_start + cop1_first_lap
                 + [Path([mat.vertical(0.0, hh)], "COP1 A11 spoke out to N"),
                    cop1_lap("L2 upper lobe clockwise from N"),
                    cop1_pursuit_south,
                    Lazy(cop1_after_uturn, "P5 retraces from wherever P4 fires")])

    # ---- COP2: the exact 180 degree mirror, on the LOWER LOBE ------------
    # Nose SOUTH at the start, out to S, right onto the bottom rail (west),
    # SW corner, left rail north, SW FILLET into the spine, spine east through
    # the hub, ending at the EAST CUSP.
    if lead2:
        cop2_start = [Path([mat.vertical(hh, -hh)], "COP2 A0 hub -> S")]
        cop2_first_lap = [cop2_lap("L1 lower lobe clockwise from S", False)]
    else:
        cop2_start = [mat.lobe_path(
            D, mat.at_S_tee_w, +1, lap_from_S_tee,
            "COP2 L1 hub -> S -> (rounded tee) -> lower lobe clockwise",
            lead=[mat.vertical(hh, -hh), mat.tee_corner((0.0, -hh), 270.0, 180.0)])]
        cop2_first_lap = []

    routes[1] = (cop2_start + cop2_first_lap
                 + [Path([mat.vertical(0.0, -hh)], "COP2 A11 spoke out to S"),
                    cop2_lap("L2 lower lobe clockwise, then the pursuit", True)])

    # ---- the robbers ----------------------------------------------------
    # Parked off-road on the bank, blind straight south onto the bottom rail
    # (OPEN LOOP -- there is no line under the bar until they get there), one
    # pivot, then opposite ways round the LOWER LOBE until arrested. ROB1 is
    # the western car and goes west, which is clockwise; ROB2 is the eastern
    # car and goes east, which is counter-clockwise. Neither can reach the
    # upper lobe without going through a cusp, and both cusps turn them back
    # along the spine.
    bx1 = sd["bank"]["ROB1_X"]
    routes[2] = [None, mat.lobe_path(D, mat.lobe_coord(D, bx1, -hh), +1, LONG,
                                     "ROB1 lower lobe clockwise (west first)")]
    bx2 = sd["bank"]["ROB2_X"]
    routes[3] = [None, mat.lobe_path(D, mat.lobe_coord(D, bx2, -hh), -1, LONG,
                                     "ROB2 lower lobe counter-clockwise (east first)")]
    return routes


# ==========================================================================
# THE PLAYER
# ==========================================================================

class Agent(object):
    def __init__(self, role, x, y, deg, segments, cursor):
        self.role = role
        self.x = x
        self.y = y
        self.deg = deg
        self.segments = segments
        self.seg_i = 0
        self.seg = segments[0]
        self.s = cursor
        self.prev_step = None
        # the ultrasonic, latched with hysteresis exactly as script_main does
        self.estop = False
        self.next_poll_ms = 0
        self.gap_cm = 0.0
        # measurements, not state
        self.moved = 0.0
        self.max_off_road = 0.0
        self.estop_ms = 0
        self.notes = []


class Player(object):
    """Integrates all four roles at the robot's own loop period."""

    #: Contact-resolution passes per tick. Four bodies; with the e-stop working
    #: there is normally nothing to resolve at all, so this is a backstop.
    SEPARATION_PASSES = 8

    def __init__(self, sd, table, labels, contacts=True):
        self.sd = sd
        self.T = table
        self.labels = labels
        self.contacts = contacts
        self.mat = Mat(sd)
        self.routes = build_routes(self.mat, sd, table, labels)

        sp = sd["speeds"]
        self.pct_v = _pct_to_v(sd)
        self.v_fast = sp["V_FAST"]
        rb = sd["robot"]
        self.bar = rb["BAR_AHEAD_OF_AXIS"]
        #: The body. The axis sits at the middle of robot.LEN -- which is the
        #: same statement as BAR_AHEAD_OF_AXIS == LEN/2, since the sensor bar is
        #: on the front edge -- and the bracket hangs BRACKET_OVERHANG past the
        #: nose. Asserted rather than assumed, because if the two ever disagree
        #: the body is drawn somewhere other than where the driving thinks it is.
        self.nose = rb["LEN"] / 2.0 + rb["BRACKET_OVERHANG"]
        self.tail = rb["LEN"] / 2.0
        self.half_w = rb["WID"] / 2.0
        if abs(rb["LEN"] / 2.0 - self.bar) > 1e-9:
            raise ValueError(
                "robot.LEN/2 (%.3f) is not robot.BAR_AHEAD_OF_AXIS (%.3f). The "
                "footprint here puts the wheel axis at the middle of the body "
                "and the sensor bar on its front edge; if that is no longer "
                "true the config has to say where the axis sits and this has to "
                "read it." % (rb["LEN"] / 2.0, self.bar))
        if abs(rb["LEN"] + rb["BRACKET_OVERHANG"] - rb["LEN_WITH_BRACKET"]) > 1e-9:
            raise ValueError("robot.LEN + BRACKET_OVERHANG != LEN_WITH_BRACKET")

        self.pivot_dps = sd["turning"]["PIVOT_RATE_DPS"]
        #: Yaw ceiling while DRIVING. The tightest curve on the mat is the
        #: corner radius, so line-following at v needs v / CORNER_R; that is
        #: the physical ceiling and it is what the follower is allowed.
        self.corner_r = sd["geometry"]["CORNER_R"]
        self.loop_ms = sd["follow"]["LOOP_MS"]
        fo = sd["follow"]
        self.estop_cm = fo["ESTOP_CM"]
        self.estop_clear_cm = fo["ESTOP_CLEAR_CM"]
        self.estop_poll_ms = fo["ESTOP_POLL_MS"]

        # measurements
        self.max_overlap = 0.0
        self.max_overlap_t = -1
        self.max_step = 0.0

        self.agents = []
        for role in range(4):
            x, y, deg = self.start_pose(role)
            seg = self.routes[role][0]
            if seg is None:
                cursor = 0.0
            else:
                # config places a cop by its SENSOR BAR, and the cursor IS the
                # bar: it is the point the car is trying to put its sensors on.
                ux, uy = self._u(deg)
                cursor, _d = seg.project(x + self.bar * ux, y + self.bar * uy)
            self.agents.append(Agent(role, x, y, deg, self.routes[role], cursor))

        # The routes are only choreography if they describe the table that is
        # actually flashed. One pivot, one hand-over.
        for role in range(4):
            n_piv = len([1 for i in range(self.T["step_count"](role))
                         if self.T["step_kind"](role, i) == self.T["KIND_PIVOT"]])
            n_seg = len(self.routes[role]) - 1
            if n_piv != n_seg:
                raise ValueError(
                    "role %s has %d PIVOT steps but the route hands over %d "
                    "times (lead-in pivot detected: COP1 %d, COP2 %d). "
                    "robot/script.py and the routes in sim/script_sim.py no "
                    "longer describe the same demo."
                    % (ROLE_NAMES[role], n_piv, n_seg,
                       lead_in_pivots(table, labels, 0),
                       lead_in_pivots(table, labels, 1)))
            if len(self.labels[role]) != self.T["step_count"](role):
                raise ValueError(
                    "role %s: robot/script.py has %d steps, the generator makes "
                    "%d. robot/script.py is stale -- run python3 -m sim.gen_script."
                    % (ROLE_NAMES[role], self.T["step_count"](role),
                       len(self.labels[role])))

    # -- the start ----------------------------------------------------------

    def start_pose(self, role):
        """Where a robot begins, DERIVED, never hand-placed.

        THE COPS START AT THE HUB, BACK TO BACK. The operator's setup rule is
        "both in the centre, one facing north and one facing south, with a 3 cm
        gap between them about the origin" -- so the gap is between their two
        nearest BODY EDGES, which for two cars driving apart are their TAILS.
        Everything else falls out:

            tail edge  =  gap/2  from the origin
            wheel axis =  gap/2 + robot.LEN/2   from the origin
            sensor bar =  that + BAR_AHEAD_OF_AXIS

        That is a setup a person can actually reproduce -- two cars touching a
        3 cm spacer on the centre cross -- which is the whole point of moving
        the start here from the rim.

        The robbers are unchanged: config gives them by WHEEL AXIS, because they
        are aligned against the bank's yellow box edge rather than against a
        line.
        """
        st = self.sd["start"]
        if role in (0, 1):
            off = COP_BACK_TO_BACK_GAP_CM / 2.0 + self.sd["robot"]["LEN"] / 2.0
            if role == 0:
                return 0.0, +off, 90.0          # nose NORTH
            return 0.0, -off, 270.0             # nose SOUTH
        axis = st["ROB1_AXIS"] if role == 2 else st["ROB2_AXIS"]
        return float(axis[0]), float(axis[1]), float(st["ROBBER_HEADING_DEG"])

    @staticmethod
    def _u(deg):
        a = math.radians(deg)
        return math.cos(a), math.sin(a)

    def speed_of(self, role, i):
        if i < 0:
            return 0.0
        k = self.T["step_kind"](role, i)
        if k in (self.T["KIND_FOLLOW"], self.T["KIND_CREEP"]):
            arg = self.T["step_arg"](role, i)
            if arg not in self.pct_v:
                raise ValueError(
                    "step %d of %s commands %d percent, which is not one of the "
                    "calibrated points in scripted_demo.speeds. This file will "
                    "not invent a percent -> cm/s curve." % (i, ROLE_NAMES[role], arg))
            return self.pct_v[arg]
        return 0.0

    # -- bodies -------------------------------------------------------------

    def body(self, ag):
        return footprint(ag.x, ag.y, ag.deg, self.nose, self.tail, self.half_w)

    def forward_gap(self, ag, polys):
        """What the ultrasonic reads, in cm.

        The beam is modelled as a corridor one robot wide straight ahead; the
        answer is the distance from the NOSE to the nearest point of another
        BODY inside it. 0.0 means nothing in range, which is exactly what
        hal_read_distance_cm returns and exactly what script_main.check_estop
        treats as clear.

        Only robot bodies are obstacles. There are no walls, no hands and no
        props in this model, and a real ultrasonic would see all three.
        """
        ux, uy = self._u(ag.deg)
        lx, ly = -uy, ux
        best = 0.0
        for other in self.agents:
            if other is ag:
                continue
            pts = []
            for px, py in polys[other.role]:
                dx, dy = px - ag.x, py - ag.y
                pts.append((dx * ux + dy * uy, dx * lx + dy * ly))
            clipped = _clip_beam(pts, self.half_w, self.nose)
            if not clipped:
                continue
            ahead = min(p[0] for p in clipped) - self.nose
            if ahead < 0.01:
                ahead = 0.01           # overlapping; the separator handles it
            if best == 0.0 or ahead < best:
                best = ahead
        return best

    def poll_estop(self, ag, t_ms, polys):
        """script_main.check_estop, exactly: polled at ESTOP_POLL_MS rather than
        every pass, latched, with hysteresis, and a reading of 0 meaning
        "nothing in range" rather than "touching"."""
        if t_ms < ag.next_poll_ms:
            return
        ag.next_poll_ms = t_ms + self.estop_poll_ms
        gap = self.forward_gap(ag, polys)
        ag.gap_cm = gap
        if not ag.estop:
            if 0.0 < gap <= self.estop_cm:
                ag.estop = True
        else:
            if gap <= 0.0 or gap >= self.estop_clear_cm:
                ag.estop = False

    # -- one tick -----------------------------------------------------------

    def tick(self, t_ms, dt_s):
        polys = [self.body(ag) for ag in self.agents]
        if self.contacts:
            for ag in self.agents:
                self.poll_estop(ag, t_ms, polys)

        for ag in self.agents:
            ag.moved = 0.0
            x0, y0 = ag.x, ag.y
            i = self.T["step_at"](ag.role, t_ms)
            if ag.prev_step is not None and i != ag.prev_step:
                if self.T["step_kind"](ag.role, ag.prev_step) == self.T["KIND_PIVOT"]:
                    # The step boundary is the clock's, not the wheels'. A pivot
                    # the e-stop interrupted still ENDS on time, because the
                    # clock does not stop -- so the hand-over happens either way.
                    self._hand_over(ag)
            ag.prev_step = i
            if i < 0:
                continue
            if ag.estop:
                # hal_stop() and `continue`, before apply_step. No drive, no
                # pivot, and THE CLOCK RUNS ON: the car loses this time and does
                # not get it back.
                ag.estop_ms += self.loop_ms
                continue
            k = self.T["step_kind"](ag.role, i)
            if k == self.T["KIND_PIVOT"]:
                sign = -1.0 if self.T["step_arg"](ag.role, i) > 0 else 1.0
                ag.deg = (ag.deg + sign * self.pivot_dps * dt_s) % 360.0
            elif k == self.T["KIND_CREEP"]:
                # OPEN LOOP. No steering: script_main drives KIND_CREEP as a
                # bare hal_motors(pct, pct) and never consults the follower.
                v = self.speed_of(ag.role, i)
                ux, uy = self._u(ag.deg)
                ag.x += v * dt_s * ux
                ag.y += v * dt_s * uy
                ag.s += v * dt_s
            elif k == self.T["KIND_FOLLOW"]:
                self._follow(ag, self.speed_of(ag.role, i), dt_s)
            # HOLD and DONE: motors off.
            ag.moved = math.hypot(ag.x - x0, ag.y - y0)

        if self.contacts:
            self._resolve_contacts(t_ms, dt_s)
        for ag in self.agents:
            if ag.moved > self.max_step:
                self.max_step = ag.moved

    def _resolve_contacts(self, t_ms, dt_s):
        """Bodies never interpenetrate.

        Three rules, and CLAUDE.md records the measured failure behind each:

          * push AWAY FROM THE OTHER BODY, along the axis the two bodies define,
            never backwards along anybody's own heading;
          * separating is moving, so it obeys the same speed limit -- a body's
            drive step and its shove together may not exceed V_FAST * dt;
          * a body the script has stopped does not shove one that is driving.
            A dead robber cannot push a cop; the cop that drove into it is the
            one that backs out.
        """
        cap = self.v_fast * dt_s
        for _pass in range(self.SEPARATION_PASSES):
            worst = 0.0
            for i in range(4):
                for k in range(i + 1, 4):
                    a, b = self.agents[i], self.agents[k]
                    mtv = overlap_mtv(self.body(a), self.body(b))
                    if mtv is None:
                        continue
                    ux, uy, depth = mtv
                    if depth > worst:
                        worst = depth
                    wa, wb = self._shove_share(a, b)
                    self._shift(b, +ux * depth * wb, +uy * depth * wb, cap)
                    self._shift(a, -ux * depth * wa, -uy * depth * wa, cap)
            if worst <= 1e-9:
                break
        # what is LEFT after the passes -- the number that has to be zero
        left = 0.0
        for i in range(4):
            for k in range(i + 1, 4):
                mtv = overlap_mtv(self.body(self.agents[i]), self.body(self.agents[k]))
                if mtv is not None and mtv[2] > left:
                    left = mtv[2]
        if left > self.max_overlap:
            self.max_overlap = left
            self.max_overlap_t = t_ms

    def _shove_share(self, a, b):
        ma, mb = a.moved > 1e-12, b.moved > 1e-12
        if ma and not mb:
            return 1.0, 0.0
        if mb and not ma:
            return 0.0, 1.0
        return 0.5, 0.5

    def _shift(self, ag, dx, dy, cap):
        d = math.hypot(dx, dy)
        if d <= 1e-12:
            return
        room = cap - ag.moved
        if room <= 0.0:
            return
        if d > room:
            f = room / d
            dx, dy, d = dx * f, dy * f, room
        ag.x += dx
        ag.y += dy
        ag.moved += d

    def _hand_over(self, ag):
        """A pivot has finished. The car now faces the next road; put its
        cursor on it. The cursor lands BAR_AHEAD_OF_AXIS along the new road
        from the axis's own projection, because that is where the sensor bar
        is once the axis is on the junction -- which is exactly what the CREEP
        before every pivot exists to arrange."""
        ag.seg_i += 1
        seg = ag.segments[ag.seg_i]
        if isinstance(seg, Lazy):
            seg = seg.fn(ag)
        ag.seg = seg
        s0, _d = seg.project(ag.x, ag.y)
        ag.s = min(seg.length, s0 + self.bar)

    def _follow(self, ag, v, dt_s):
        """Line following, as a chase. CLOSED LOOP.

        The cursor is the scripted odometer -- it advances at the commanded
        speed whatever the car manages. The car drives at the commanded speed
        toward the cursor point and stops BAR_AHEAD_OF_AXIS short of it. On a
        straight that reproduces the road exactly; at a dead end the cursor
        stops and the car rolls up and holds; after a pivot that left it off
        the line it converges, losing the ground the correction costs; and
        after an e-stop the cursor has run on without it, so it comes back onto
        the line behind where the script thinks it is, which is the point.
        """
        if ag.seg is None:
            return
        ag.s = min(ag.seg.length, ag.s + v * dt_s)
        tx, ty = ag.seg.point(ag.s)
        dx, dy = tx - ag.x, ty - ag.y
        d = math.hypot(dx, dy)
        if d > 1e-9:
            want = math.degrees(math.atan2(dy, dx))
            yaw_max = math.degrees(v / self.corner_r) * dt_s
            err = _wrap180(want - ag.deg)
            ag.deg = (ag.deg + max(-yaw_max, min(yaw_max, err))) % 360.0
        step = min(v * dt_s, max(0.0, d - self.bar))
        if step > 0.0:
            ux, uy = self._u(ag.deg)
            ag.x += step * ux
            ag.y += step * uy
        px, py = ag.seg.point(min(ag.seg.length, ag.s))
        off = abs(math.hypot(px - ag.x, py - ag.y) - self.bar)
        if off > ag.max_off_road:
            ag.max_off_road = off


# ==========================================================================
# THE TRACE
# ==========================================================================

def _r(v, n=4):
    return round(float(v) + 0.0, n)


def flatten(piece, n, include_end):
    """One curve as drawing points, at trace.ARC_POINTS resolution.

    A Line needs no sampling; an Arc gets n points per quarter. `include_end`
    is off when the piece is one link of a longer chain (the next piece opens
    on the same point) and on when the polyline stops here.

    DRAWING RESOLUTION ONLY. No robot position is computed from these -- the
    player drives the true Arc and only the picture is sampled -- so a coarse
    ARC_POINTS costs picture quality and nothing else.
    """
    if isinstance(piece, Line):
        pts = [piece.point(0.0)]
    else:
        pts = [piece.point(piece.length * k / float(n)) for k in range(n)]
    if include_end:
        pts.append(piece.point(piece.length))
    return [[_r(p[0]), _r(p[1])] for p in pts]


def chain_points(pieces, n):
    out = []
    for k, piece in enumerate(pieces):
        out.extend(flatten(piece, n, k == len(pieces) - 1))
    return out


def mat_block(mat, sd, ply):
    """The drawing, in the shape docs/script_trace_schema.md fixes."""
    tc = sd["trace"]
    n = int(tc["ARC_POINTS"])

    # `outer` is a LIST OF OPEN POLYLINES, not a closed rim. There are two --
    # the upper rim run and the lower rim run -- and each stops dead on a fillet
    # tangent point at (+-OUTER_W/2, +-CORNER_R). The rail between the two
    # tangent points at each end DOES NOT EXIST on the printed mat, so nothing
    # is drawn there and nothing is driven there. The rim is not a lap.
    outer = [chain_points(run, n) for run in mat.rim_runs]

    nodes = sd["nodes"]
    # cross_h is the STRAIGHT SPINE ONLY: -SPOKE_EC_STRAIGHT .. +SPOKE_EC_
    # STRAIGHT at y = 0. IT DOES NOT REACH THE RAIL, and it must not be "fixed"
    # so that it does. Each end of it is a CUSP: the two quarter arcs in
    # `fillets` are both tangent to the spine THERE, at the same point, and
    # curve away to meet the rail at (+-OUTER_W/2, +-CORNER_R).
    #
    # nodes.E and nodes.W stay at (+-OUTER_W/2, 0), and they are NOT ON ANY
    # ROAD -- they sit in open navy where the deleted rail used to be. They are
    # kept as LABELS. Do not "fix" a road to reach them: the whole point of the
    # cusp is that a car coming south down the right rail cannot continue south
    # through E, it is forced to curve west into the spine.
    cross_h = [[_r(-mat.spoke), 0.0], [_r(mat.spoke), 0.0]]
    cross_v = [[0.0, _r(nodes["S"][1])], [0.0, _r(nodes["N"][1])]]

    # The four fillets, in the order the schema fixes: NE, SE, NW, SW. Each is
    # drawn RAIL -> CUSP so that it ENDS on (+-SPOKE_EC_STRAIGHT, 0), and each
    # is the SAME Arc object the routes line-follow, so the drawn road cannot
    # drift from the driven one.
    fillets = [flatten(mat.fillet(ns, ew, True), n, True)
               for ns, ew in ((+1, +1), (-1, +1), (+1, -1), (-1, -1))]

    facing = {"east": 0.0, "north": 90.0, "west": 180.0, "south": 270.0}
    corner = {"top-right": (1, 1), "bottom-right": (1, -1),
              "bottom-left": (-1, -1), "top-left": (-1, 1)}
    signs = []
    for p in sd["signs"]["PLACEMENTS"]:
        sx, sy = corner[p["corner"]]
        signs.append({"x": _r(sx * mat.hw), "y": _r(sy * mat.hh),
                      "facing_deg": facing[p["faces"]],
                      "colour": p["color"],
                      "label": "STOP" if p["kind"] == "stop" else "LIMIT"})

    bk = sd["bank"]
    # The bank's north gap is the one untaped number, and config resolves it by
    # giving the robbers' start axis outright. Placed from that, so the box and
    # the cars in it cannot disagree.
    top = sd["start"]["ROB1_AXIS"][1] + bk["ROBBER_FROM_TOP"]
    bank = {"x": _r(bk["WEST_GAP"]), "y": _r(top - bk["BOX_H"]),
            "w": _r(bk["BOX_W"]), "h": _r(bk["BOX_H"])}

    return {"outer": outer, "cross_h": cross_h, "cross_v": cross_v,
            "fillets": fillets,
            "nodes": {k: [_r(v[0]), _r(v[1])] for k, v in nodes.items()
                      if k in ("C", "N", "S", "E", "W")},
            "bank": bank, "signs": signs}


def simulate(sd=None, table=None, labels=None):
    """Play the table back and return the trace dict. Touches no disk.

    This is the importable entry point: `from sim.script_sim import simulate`
    gets the whole trace in memory without a file ever existing.
    """
    return run(sd, table, labels)[0]


def run(sd=None, table=None, labels=None, contacts=True):
    """simulate(), plus the Player it ran on -- which the summary needs and
    nothing else should."""
    sd = sd or load_cfg()
    table = table or load_table()
    labels = labels or load_labels()

    total = int(table["TOTAL_MS"])
    dt_ms = int(sd["trace"]["DT_MS"])
    loop_ms = int(sd["follow"]["LOOP_MS"])
    if dt_ms % loop_ms != 0 or total % dt_ms != 0:
        raise ValueError(
            "trace.DT_MS (%d) must be a whole multiple of follow.LOOP_MS (%d) "
            "and divide TOTAL_MS (%d)." % (dt_ms, loop_ms, total))
    n_frames = total // dt_ms + 1
    per_frame = dt_ms // loop_ms
    dt_s = loop_ms / 1000.0

    ply = Player(sd, table, labels, contacts=contacts)

    steps = []
    for role in range(4):
        for i in range(table["step_count"](role)):
            steps.append({"role": role, "index": i,
                          "start_ms": table["step_start_ms"](role, i),
                          "ms": table["step_ms"](role, i),
                          "kind": table["step_kind"](role, i),
                          "arg": table["step_arg"](role, i),
                          "label": labels[role][i]})

    frames = []
    for fi in range(n_frames):
        # COMPUTED, never accumulated.
        t_ms = fi * dt_ms
        if fi > 0:
            for k in range(per_frame):
                ply.tick((fi - 1) * dt_ms + k * loop_ms, dt_s)
        agents = []
        for ag in ply.agents:
            i = table["step_at"](ag.role, t_ms)
            if i < 0:
                kind = table["step_kind"](ag.role, table["step_count"](ag.role) - 1)
                v = 0.0
            else:
                kind = table["step_kind"](ag.role, i)
                v = ply.speed_of(ag.role, i)
            if ag.estop:
                v = 0.0
            agents.append({"x": _r(ag.x), "y": _r(ag.y),
                           "deg": _r(ag.deg % 360.0), "step": i,
                           "kind": kind, "v": _r(v),
                           "estop": 1 if ag.estop else 0})
        frames.append({"t_ms": t_ms, "agents": agents})

    rb = sd["robot"]
    trace = {
        "meta": {
            "total_ms": total,
            "dt_ms": dt_ms,
            "n_frames": n_frames,
            "source": SOURCE,
            "provisional": True,
            "geometry_warning": geometry_warning(sd, table, labels),
        },
        "mat": mat_block(ply.mat, sd, ply),
        # ADDED TO THE SCHEMA: a renderer cannot draw a body it has no
        # dimensions for, and the operator's complaint was that robots looked
        # like points and phased through each other. All four cars are the same
        # size. Lengths in cm, in the mat frame; the pose in `frames` is the
        # WHEEL AXIS and the body is carried on it, nose along `deg`.
        "robot": {"len": _r(rb["LEN"]), "wid": _r(rb["WID"]),
                  "bracket": _r(rb["BRACKET_OVERHANG"]),
                  "bar_ahead": _r(rb["BAR_AHEAD_OF_AXIS"]),
                  "nose": _r(ply.nose), "tail": _r(ply.tail),
                  "estop_cm": _r(sd["follow"]["ESTOP_CM"])},
        "roles": list(ROLE_NAMES),
        "steps": steps,
        "frames": frames,
    }
    return trace, ply


# ==========================================================================
# WHAT THE PLAYBACK MEASURED
# ==========================================================================

def _dist(a, b):
    return math.hypot(a["x"] - b["x"], a["y"] - b["y"])


def route_lines(ply):
    """One line per role saying what its route actually is, segment by segment.
    The routes are choreography and this is how a reader checks that the
    choreography is the one the labels claim."""
    out = []
    for role in range(4):
        names = []
        for seg in ply.routes[role]:
            if seg is None:
                names.append("(parked on the bank, off-road)")
            elif isinstance(seg, Lazy):
                names.append("<built when the u-turn fires: %s>" % seg.note)
            else:
                names.append("%s [%.1f cm]" % (seg.name, seg.length))
        out.append("%s: %s" % (ROLE_NAMES[role], "  ->  ".join(names)))
    return out


def findings(trace, ply, sd, table, before=None):
    """Everything the run learned that a frame trace cannot say by itself.

    None of it is a config edit and none of it is applied: this is a rehearsal
    reporting what the flashed table does on the reconstructed mat.
    """
    out = []
    frames = trace["frames"]
    tl = sd["timeline"]
    radius = tl["CAPTURE_RADIUS_CM"]
    mat = ply.mat

    # --- ARE WE DRIVING ON THE ROADS THAT ARE DRAWN? ----------------------
    worst_off = [0.0] * 4
    worst_off_t = [-1] * 4
    worst_follow = [0.0] * 4
    ghost = [float("inf")] * 4
    for fr in frames:
        for role in range(4):
            a = fr["agents"][role]
            d = nearest_on(mat.network, a["x"], a["y"])
            if d > worst_off[role]:
                worst_off[role], worst_off_t[role] = d, fr["t_ms"]
            if a["kind"] == table["KIND_FOLLOW"] and d > worst_follow[role]:
                worst_follow[role] = d
            g = mat.deleted_rail_gap(a["x"], a["y"])
            if g < ghost[role]:
                ghost[role] = g
    for role in range(4):
        out.append(
            "%s: furthest from any DRAWN road %.2f cm (at t=%d ms); worst while "
            "line-following %.2f cm; closest it ever comes to the DELETED rail "
            "at (+-%.1f, -%.1f..+%.1f) is %.1f cm"
            % (ROLE_NAMES[role], worst_off[role], worst_off_t[role],
               worst_follow[role], mat.hw, mat.r, mat.r, ghost[role]))
    out.append("     (a robber parked on the bank is legitimately off-road by "
               "about %.1f cm until BREAKOUT_MS, and leg B1 drives it onto the "
               "rail OPEN LOOP; the line-following column is the one that says "
               "whether a route is real)"
               % abs(sd["start"]["ROB1_AXIS"][1] + mat.hh))

    # --- BODIES ------------------------------------------------------------
    if before is not None:
        out.append(
            "worst body-to-body overlap WITHOUT bodies/e-stop/contact modelled: "
            "%.2f cm at t=%d ms -- that is two %0.1f x %0.1f cm cars in the same "
            "place, which is what phasing through each other looks like"
            % (before[0], before[1], sd["robot"]["LEN"], sd["robot"]["WID"]))
    out.append("worst body-to-body overlap WITH them modelled: %.2f cm%s"
               % (ply.max_overlap,
                  "" if ply.max_overlap <= 0.0
                  else " at t=%d ms -- THIS MUST BE 0.00" % ply.max_overlap_t))
    out.append("furthest any robot moved in one %d ms tick: %.4f cm, against a "
               "ceiling of V_FAST * dt = %.4f cm (drive AND shove together)"
               % (sd["follow"]["LOOP_MS"], ply.max_step,
                  sd["speeds"]["V_FAST"] * sd["follow"]["LOOP_MS"] / 1000.0))
    for ag in ply.agents:
        if ag.estop_ms:
            out.append("%s spent %d ms stopped on the ultrasonic (ESTOP_CM %.1f "
                       "cm). The script clock ran on through all of it; that "
                       "ground is lost, not made up."
                       % (ROLE_NAMES[ag.role], ag.estop_ms, sd["follow"]["ESTOP_CM"]))
    if not any(ag.estop_ms for ag in ply.agents):
        out.append("no robot ever e-stopped: nothing came within ESTOP_CM %.1f "
                   "cm of another body all run" % sd["follow"]["ESTOP_CM"])

    # --- the arrests. The table declares them by the clock; the mat decides.
    for role, name, trap_ms in ((2, "ROB1", tl["TRAP1_MS"]),
                                (3, "ROB2", tl["TRAP2_MS"])):
        best, best_t = float("inf"), -1
        windows = []
        inside = False
        for fr in frames:
            if fr["t_ms"] > trap_ms:
                # past its own arrest the robber is parked; a cop wandering
                # back later is not a capture opportunity the script could use.
                break
            d = min(_dist(fr["agents"][role], fr["agents"][0]),
                    _dist(fr["agents"][role], fr["agents"][1]))
            if d < best:
                best, best_t = d, fr["t_ms"]
            if d <= radius and not inside:
                windows.append([fr["t_ms"], fr["t_ms"]])
                inside = True
            elif d > radius and inside:
                windows[-1][1] = fr["t_ms"]
                inside = False
        at = [fr for fr in frames if fr["t_ms"] == trap_ms]
        d_at = min(_dist(at[0]["agents"][role], at[0]["agents"][0]),
                   _dist(at[0]["agents"][role], at[0]["agents"][1])) if at else -1.0
        out.append(
            "%s: at the scripted arrest (t=%d ms) the nearest cop is %.1f cm "
            "away, against CAPTURE_RADIUS_CM %.1f -- %s"
            % (name, trap_ms, d_at, radius,
               "CLOSES" if d_at <= radius else "DOES NOT CLOSE"))
        out.append(
            "     closest approach before then %.1f cm at t=%d ms; a cop is "
            "actually inside the radius during %s"
            % (best, best_t,
               ", ".join("%d..%d ms" % (a, b) for a, b in windows) or "NO INTERVAL"))

    # --- the hub meet (M5), which is the graded one. Both cops START at the
    # hub now, so "arrived" means the first time back inside it after leaving.
    hub_r = sd["geometry"]["CORNER_R"]
    arrive = []
    for role in (0, 1):
        left = False
        first = None
        for fr in frames:
            if fr["t_ms"] >= table["BREAKOUT_MS"]:
                break
            d = math.hypot(fr["agents"][role]["x"], fr["agents"][role]["y"])
            if d > hub_r:
                left = True
            elif left:
                first = fr["t_ms"]
                break
        arrive.append(first)
    out.append("hub meet: cop 1 back inside CORNER_R of the hub at t=%s ms, cop "
               "2 at t=%s ms (SYNC_TOLERANCE_MS %d). Both START at the hub now, "
               "so this is the first RETURN, not the first arrival."
               % (arrive[0], arrive[1], sd["test"]["SYNC_TOLERANCE_MS"]))

    close, close_t = float("inf"), -1
    for fr in frames:
        if fr["t_ms"] > table["BREAKOUT_MS"]:
            break
        d = _dist(fr["agents"][0], fr["agents"][1])
        if d < close:
            close, close_t = d, fr["t_ms"]
    out.append("closest the two cops' AXES come during patrol: %.1f cm at t=%d "
               "ms (bodies are robot.LEN %.1f cm long, so axes %.1f cm apart "
               "nose to nose is bodies touching; contact IS modelled now)"
               % (close, close_t, sd["robot"]["LEN"], sd["robot"]["LEN"]))

    for ag in ply.agents:
        out.append("%s: worst gap between the car and the line it is following "
                   "%.2f cm (the follower converging after a pivot, an e-stop or "
                   "an over-driven leg, not clock drift)"
                   % (ROLE_NAMES[ag.role], ag.max_off_road))
    return out


APPROXIMATIONS = [
    "THE MAT IS TWO LOBES SHARING THE SPINE, NOT A RIM WITH A CROSS ON IT. The "
    "rail between the two fillet tangent points at each end -- (+-OUTER_W/2, "
    "-CORNER_R) to (+-OUTER_W/2, +CORNER_R) -- DOES NOT EXIST, so there is no "
    "closed lap round the outside and every route here runs a LOBE. mat.outer "
    "is a LIST of two OPEN polylines because of it. This is the settled shape "
    "(docs/mat_topology_v2.md, confirmed against a photograph of the printed "
    "mat on 2026-07-30) and it is still RECONSTRUCTED: the fillet radius is the "
    "operator's 10 cm and the arc their 5*pi, neither taped.",

    "The four FILLETS are true quarter arcs of radius CORNER_R, tangent to a "
    "rail at (+-OUTER_W/2, +-CORNER_R) and to the spine at "
    "(+-SPOKE_EC_STRAIGHT, 0). Both arcs at one end are tangent to the spine AT "
    "THE SAME POINT, which is what makes it a cusp rather than a Y with a stem. "
    "They are BOTH DRIVEN AND DRAWN, from the same Arc objects, so the drawn "
    "road cannot drift from the driven one; assert_fillet_closes() fails the "
    "run if a config edit breaks SPOKE_EC_STRAIGHT + CORNER_R == OUTER_W/2 or "
    "pi/2 * CORNER_R == FILLET_ARC.",

    "THE COPS' START IS DERIVED FROM ONE NUMBER THAT IS NOT IN THE CONFIG YET. "
    "COP_BACK_TO_BACK_GAP_CM = 3.0 at the top of this file is the gap between "
    "the two cops' nearest body edges; their axes then sit gap/2 + robot.LEN/2 "
    "either side of the origin, noses north and south. IT BELONGS IN "
    "config/mat_config.json -> scripted_demo.start as COP_BACK_TO_BACK_GAP_CM, "
    "and scripted_demo.start.COP1_BAR / COP1_HEADING_DEG / COP2_BAR / "
    "COP2_HEADING_DEG are now STALE -- they still place the cops on the rim "
    "facing along it. Nothing here edits that file.",

    "THE ROBOTS HAVE BODIES AND THE ULTRASONIC E-STOP IS MODELLED, but the beam "
    "is not. The sensor is treated as a corridor one robot wide straight ahead "
    "and the reading as the gap from the nose to the nearest other BODY inside "
    "it; a real ultrasonic has a spreading cone, sees walls, hands and the "
    "sign posts, and misses things at a glancing angle. Only robot bodies are "
    "obstacles here. Polling, latching and hysteresis are script_main."
    "check_estop's own -- ESTOP_POLL_MS, ESTOP_CM, ESTOP_CLEAR_CM, and a "
    "reading of 0 meaning 'nothing in range'.",

    "CONTACT is resolved by pushing the two bodies apart along the axis THEY "
    "define (separating-axis, shortest push), capped so that a body's drive and "
    "its shove together never exceed V_FAST * dt, and with a body the script "
    "has stopped never shoving one that is driving. It is a backstop: with the "
    "e-stop working there is normally nothing to resolve. What it is NOT is a "
    "collision model -- no momentum, no rebound, no wheel scrub.",

    "Every leg that follows a CREEP+PIVOT runs turning.CREEP_CM (5.5 cm) long. "
    "The creep exists to put the wheel axis on the junction, which leaves the "
    "sensor bar 5.5 cm along the new road -- and gen_script measures the next "
    "leg from the junction, not from the bar. Not fixed here; it is a "
    "generator/config question.",

    "ROBBER_PIVOT_MS is 1000 ms, which at the calibrated PIVOT_RATE_DPS of 100 "
    "deg/s is a 100 degree swing, not 90. The robbers leave the bank 10 degrees "
    "past square and the follower pulls them back onto the rail. turning."
    "TURN_90_MS (900 ms) is the value that would turn a right angle.",

    "EVERY LEG AFTER [BREAK OFF] IS COARSE BY DESIGN -- gen_script says so. "
    "They are plain 'drive this fast for this long' with no landmark in them, "
    "so the routes here are read off the leg LABELS and off what the table "
    "physically forces: cop 1 pivots LEFT out of the hub, which can only put it "
    "on the vertical road southbound; its u-turn RETRACES, which is what "
    "resolves the fork at the cusp without this file preferring a corner. "
    "Distances along those routes are consequences, not intentions.",

    "Where the table has no pivot budgeted for a 90-degree turn at N or S -- "
    "the coarse pursuit legs, and the lead-out from the new hub start until the "
    "timeline grows a lead-in leg -- the sim ROUNDS the corner with radius "
    "CORNER_R so the nose sweeps instead of snapping. N and S are square tees "
    "on the mat and each of those turns really costs JUNCTION_BRAKE_MS + "
    "TURN_90_MS that the timeline has not paid for.",

    "The two red STOP signs stand at the mat's outer corners on the rationale "
    "that a cop which failed to follow the curve would drive head-on into one. "
    "With the rail between the cusps deleted, a cop that missed the NE fillet "
    "now drives into OPEN NAVY rather than toward the bottom-right post. The "
    "stop itself is unaffected -- it happens STOP_LINE_CM before the fillet "
    "tangent point, on the rail, where it always did -- but the prop placement "
    "rationale in config's signs._README is weaker than it was.",

    "The bank's north gap is the one untaped number, so the box is placed from "
    "start.ROB1_AXIS and bank.ROBBER_FROM_TOP -- the axis is what the driving "
    "depends on, and placing the box from it means the drawn building and the "
    "cars parked in it cannot disagree.",

    "The bank exit leaves each robber BAR_AHEAD_OF_AXIS short of the rail: "
    "bank.BAR_TRIGGER_RUN (13.5 cm) walks the SENSOR BAR onto the line, which "
    "is the trigger, and the pivot then turns about the axis 5.5 cm behind it. "
    "That whole leg is OPEN LOOP -- KIND_CREEP -- because there is no line "
    "under the bar on the bank; the follower only engages at leg B3, after the "
    "pivot has put the bar on the road facing the right way. How well a "
    "sensor-terminated pivot finds the road is a mat question, not a sim one.",

    "Line-following lateral error, wheel slip, battery sag and radio loss are "
    "NOT modelled. Neither is the base station's HALT. This measures the TABLE "
    "on an assumed mat; it is not a prediction of a run.",
]


# ==========================================================================
# OUTPUT
# ==========================================================================

def write_trace(trace, path):
    """One frame per line: a 1421-frame trace pretty-printed the usual way is
    tens of megabytes and nobody opens it twice."""
    d = os.path.dirname(path)
    if d and not os.path.isdir(d):
        os.makedirs(d)
    j = json.dumps
    with open(path, "w") as fh:
        fh.write("{\n")
        fh.write(' "meta": %s,\n' % j(trace["meta"], indent=2).replace("\n", "\n  "))
        fh.write(' "mat": {\n')
        mat_keys = ["outer", "cross_h", "cross_v", "fillets", "nodes", "bank",
                    "signs"]
        for i, k in enumerate(mat_keys):
            v = trace["mat"][k]
            # outer is now a LIST OF POLYLINES, so it writes one polyline per
            # line exactly the way fillets always has.
            if k in ("outer", "signs", "fillets"):
                fh.write('  "%s": [\n' % k)
                fh.write(",\n".join("   " + j(e) for e in v))
                fh.write("\n  ]")
            else:
                fh.write('  "%s": %s' % (k, j(v)))
            fh.write(",\n" if i < len(mat_keys) - 1 else "\n")
        fh.write(" },\n")
        fh.write(' "robot": %s,\n' % j(trace["robot"]))
        fh.write(' "roles": %s,\n' % j(trace["roles"]))
        fh.write(' "steps": [\n')
        fh.write(",\n".join("  " + j(s) for s in trace["steps"]))
        fh.write("\n ],\n")
        fh.write(' "frames": [\n')
        fh.write(",\n".join("  " + j(f) for f in trace["frames"]))
        fh.write("\n ]\n}\n")


def _wrap(text, width, lead, cont):
    line = ""
    first = True
    for word in text.split():
        if len(line) + len(word) + 1 > width:
            print("%s%s" % (lead if first else cont, line))
            first = False
            line = word
        else:
            line = (line + " " + word).strip()
    if line:
        print("%s%s" % (lead if first else cont, line))


def main():
    ap = argparse.ArgumentParser(
        description="Play robot/script.py back over the mat and write the "
                    "frame trace described by docs/script_trace_schema.md.")
    ap.add_argument("--out", default=OUT_PATH, help="where to write the trace")
    ap.add_argument("--no-write", action="store_true",
                    help="simulate and report, write nothing")
    ap.add_argument("--no-contacts", action="store_true",
                    help="run with bodies, the e-stop and contact resolution "
                         "switched OFF -- the 'before' measurement, points "
                         "phasing through each other. Not a valid trace.")
    args = ap.parse_args()

    sd = load_cfg()
    table = load_table()
    labels = load_labels()

    # The BEFORE number, for the one thing that has to change: run the same
    # table with bodies/e-stop/contact off and measure the overlap it produces.
    before = None
    if not args.no_contacts:
        raw, _rp = run(sd, table, labels, contacts=False)
        worst, worst_t = 0.0, -1
        ply0 = _rp
        for fr in raw["frames"]:
            polys = [footprint(a["x"], a["y"], a["deg"], ply0.nose, ply0.tail,
                               ply0.half_w) for a in fr["agents"]]
            for i in range(4):
                for k in range(i + 1, 4):
                    mtv = overlap_mtv(polys[i], polys[k])
                    if mtv is not None and mtv[2] > worst:
                        worst, worst_t = mtv[2], fr["t_ms"]
        before = (worst, worst_t)

    trace, ply = run(sd, table, labels, contacts=not args.no_contacts)

    print("Scripted-demo playback  --  sim/script_sim.py")
    print()
    print("!" * 78)
    _wrap(trace["meta"]["geometry_warning"], 76, "! ", "! ")
    print("!" * 78)
    print()

    m = trace["meta"]
    print("  source        %s (the table that gets flashed)" % m["source"])
    print("  total         %d ms   dt %d ms   frames %d   internal tick %d ms"
          % (m["total_ms"], m["dt_ms"], m["n_frames"], sd["follow"]["LOOP_MS"]))
    print("  mat           %.1f x %.1f cm, corner r %.1f, TWO LOBES of %.2f cm "
          "each sharing a %.1f cm spine (PROVISIONAL)"
          % (sd["geometry"]["OUTER_W"], sd["geometry"]["OUTER_H"],
             sd["geometry"]["CORNER_R"], ply.mat.lobe_len, 2.0 * ply.mat.lh))
    print("                the rim is NOT a lap: %.1f cm of rail is deleted at "
          "each end, between (+-%.1f, -%.1f) and (+-%.1f, +%.1f)"
          % (2.0 * ply.mat.r, ply.mat.hw, ply.mat.r, ply.mat.hw, ply.mat.r))
    print("  bodies        %.1f x %.1f cm + %.1f cm bracket, e-stop %.1f cm "
          "(clear %.1f), polled every %d ms"
          % (sd["robot"]["LEN"], sd["robot"]["WID"],
             sd["robot"]["BRACKET_OVERHANG"], sd["follow"]["ESTOP_CM"],
             sd["follow"]["ESTOP_CLEAR_CM"], sd["follow"]["ESTOP_POLL_MS"]))
    print("  start         cops back to back at the hub, %.1f cm between body "
          "edges: axes (0, %+.1f) nose N and (0, %+.1f) nose S"
          % (COP_BACK_TO_BACK_GAP_CM,
             COP_BACK_TO_BACK_GAP_CM / 2.0 + sd["robot"]["LEN"] / 2.0,
             -(COP_BACK_TO_BACK_GAP_CM / 2.0 + sd["robot"]["LEN"] / 2.0)))
    print("  steps         %d total" % len(trace["steps"]))
    for role in range(4):
        n = table["step_count"](role)
        piv = len([1 for i in range(n)
                   if table["step_kind"](role, i) == table["KIND_PIVOT"]])
        opn = len([1 for i in range(n)
                   if table["step_kind"](role, i) == table["KIND_CREEP"]])
        cls = len([1 for i in range(n)
                   if table["step_kind"](role, i) == table["KIND_FOLLOW"]])
        print("     %-5s %2d steps, %2d pivots, %d open-loop CREEP / %d "
              "closed-loop FOLLOW, %d ms, %d route segments"
              % (ROLE_NAMES[role], n, piv, opn, cls,
                 table["role_total_ms"](role), len(ply.routes[role])))
    print()
    print("  THE ROUTE EACH ROLE ACTUALLY RUNS")
    for line in route_lines(ply):
        _wrap(line, 70, "    - ", "      ")
    print()
    print("  WHAT THE PLAYBACK MEASURED (assumed geometry throughout)")
    for f in findings(trace, ply, sd, table, before):
        _wrap(f, 70, "    - ", "      ")
    print()
    print("  APPROXIMATED, AND WHY")
    for i, a in enumerate(APPROXIMATIONS):
        _wrap(a, 70, "    - ", "      ")
        if i < len(APPROXIMATIONS) - 1:
            print()
    print()

    if args.no_write:
        print("  (--no-write: nothing written)")
        return 0
    write_trace(trace, args.out)
    print("  wrote %s  (%.1f MB)"
          % (args.out, os.path.getsize(args.out) / 1e6))
    return 0


if __name__ == "__main__":
    sys.exit(main())
