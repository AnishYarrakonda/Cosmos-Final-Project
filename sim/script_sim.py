"""Play robot/script.py back over the mat and write plots/script_run.json.

    python3 -m sim.script_sim
    python3 sim/script_sim.py
    python3 sim/script_sim.py --out /tmp/other.json

WHAT THIS IS
------------
The adaptive stack decides; this does not. robot/script.py is a flat table of
(kind, ms, arg) triples -- the whole 71 second choreography, generated from
config/mat_config.json -> scripted_demo by sim/gen_script.py -- and this file is
a PLAYBACK ENGINE for it. It reads the table that gets flashed, lays the four
roles out on the mat, integrates them at the robot's own loop period, and emits
one frame trace in the shape docs/script_trace_schema.md fixes.

NO DECISION LOGIC LIVES HERE. The table says what happens and for how long. This
file says only where a road is, what a wheel does when told to turn, and what
that costs. Every route below is CHOREOGRAPHY read off the step labels in
sim/gen_script.py (_cop_circuit / _cop_role / _robber_role), not a policy.

THE MAT IS RECONSTRUCTED, NOT MEASURED
--------------------------------------
Everything geometric here is ASSUMED or PROVISIONAL unless config marks it
MEASURED, and the mat's long axis has already been wrong once by 11.4 cm --
geometry_warning() below states its provenance in full, and every run prints it.
No number produced by this file may be quoted as taped.

THE MAT THIS MODELS IS NOT THE MAT sim/mat.py MODELS. sim/mat.py and the
generated tables in robot/rules.py describe a five-node loop-and-plus in INCHES.
This one is the photographed mat, in CENTIMETRES: an outer rounded rectangle
(OUTER_W x OUTER_H, corner radius CORNER_R), one horizontal road W..C..E and one
vertical road S..C..N, with the horizontal road FILLETED into the rim at E and W
-- it curves in on a quarter arc, so a cop turns there by line-following and not
by pivoting, which is why the script has no pivot at E or W. N and S are plain
tees: a car running the rim passes straight through them. The hub C is a square
four-way and a turn there really is a pivot in place. Nothing from sim/mat.py is
imported and nothing here is reusable there.

HOW A ROBOT MOVES
-----------------
Position is reported as the WHEEL AXIS. config gives the cops by SENSOR BAR
(start.COP1_BAR) and the robbers by axis (start.ROB1_AXIS); the bar leads the
axis by robot.BAR_AHEAD_OF_AXIS along the nose, and the axis is the point a
pivot turns about, so the axis is the one honest single point for a body.

  FOLLOW  the scripted distance drives a CURSOR along the road -- the line the
          car is trying to be on. The body chases it: the axis moves at the
          commanded speed toward the cursor point and stops BAR_AHEAD_OF_AXIS
          short of it, which is where the axis sits when the bar is on the line.
          That one rule gives line following, arrival at a dead end (the cursor
          stops, the car rolls up to it and holds), and recovery after a pivot
          that left the car off the line -- with no invented constants and never
          more than v*dt of ground covered in a tick.
  CREEP   blind: straight along the current nose, no steering. This is what a
          creep IS -- it runs with the bar already past the line.
  PIVOT   in place at turning.PIVOT_RATE_DPS, sign from the step's arg (+1 right
          = clockwise = DECREASING degrees). Zero translation. The heading is a
          real output and it SWEEPS: about 11 s of this 71 s demo is a car
          standing still turning, and a renderer handed a heading re-derived
          from the road it is on cannot show any of it.
  HOLD    motors off. DONE: arrested, same thing.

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
# THE GEOMETRY CONFLICT -- stated, not resolved
# ==========================================================================

def fillet_overdrive(sd):
    """How much further the script drives from the red sign's straight to the
    hub than that route is long, in cm. Returns (scripted, drawn).

    The E/W junctions are FILLETED, so the last CORNER_R of the rim's short
    side is already curve: the fillet leaves the rail at (+-OUTER_W/2,
    +-CORNER_R), not at the E/W node. gen_script._cop_circuit measures its
    approach leg to the NODE -- short_half - STOP_LINE_CM -- and then adds the
    whole FILLET_ARC on top of it, so the same CORNER_R is spent twice.
    """
    g = sd["geometry"]
    short_half = (g["OUTER_H"] - 2.0 * g["CORNER_R"]) / 2.0
    long_half = g["OUTER_W"] / 2.0 - g["CORNER_R"]
    scripted = short_half + g["FILLET_ARC"] + g["SPOKE_EC_STRAIGHT"]
    drawn = (short_half - g["CORNER_R"]) + g["CORNER_R"] * math.pi / 2.0 + long_half
    return scripted, drawn


def geometry_warning(sd):
    """Everything about this mat that must never be quoted as measured, plus
    the one arithmetic disagreement the playback can still see. Printed AND
    carried in meta, so a reader who never sees this terminal still gets it."""
    g = sd["geometry"]
    scripted, drawn = fillet_overdrive(sd)
    long_half = g["OUTER_W"] / 2.0 - g["CORNER_R"]
    short_half = (g["OUTER_H"] - 2.0 * g["CORNER_R"]) / 2.0
    spoke_gap = g["SPOKE_EC_STRAIGHT"] - long_half
    return (
        "PROVISIONAL GEOMETRY -- RECONSTRUCTED, NOT MEASURED, and this "
        "playback uses the STORED numbers whatever they are, because every "
        "duration in robot/script.py was computed from them and the robot is "
        "going to run those durations; a sim that drew a different mat would "
        "stop measuring the thing that gets flashed. Nothing here edits the "
        "config. (1) OUTER_W is stored as %.3f cm. It was 101.400, DERIVED as "
        "2 * (SPOKE_EC_STRAIGHT %.3f + FILLET_ARC %.3f), which added an ARC "
        "LENGTH to a straight as if both were x-extents -- a quarter arc of "
        "radius CORNER_R %.3f spans only %.3f cm in x. config now records that "
        "as RESOLVED to %.3f; treat the resolution as provisional too, since "
        "it rests on a photograph and one tape reading. (2) The spoke check "
        "the stored value has to pass: A7 drives SPOKE_EC_STRAIGHT %.3f and "
        "the drawn road from the fillet's tangent point to the hub is "
        "OUTER_W/2 - CORNER_R = %.3f. They differ by %.3f cm. (3) STILL "
        "UNRESOLVED, and visible in every lap of this trace: the E/W approach "
        "legs total %.3f cm from the corner arc to the hub, but that route is "
        "%.3f cm long -- an OVER-DRIVE OF %.3f cm, which is CORNER_R spent "
        "twice. gen_script._cop_circuit measures 'approach stop line' to the E "
        "node and then adds the whole fillet, but the fillet leaves the rail "
        "CORNER_R before the node and nothing passes through the node at all. "
        "Every cop therefore arrives that far past the hub, on every lap. The "
        "one-line fix is in the generator, not here: approach = short_half - "
        "CORNER_R - STOP_LINE_CM, which turns that leg's %d ms into %d ms and "
        "lands the fillet and the spoke exactly on their landmarks."
        % (g["OUTER_W"], g["SPOKE_EC_STRAIGHT"], g["FILLET_ARC"], g["CORNER_R"],
           g["CORNER_R"], g["OUTER_W"], g["SPOKE_EC_STRAIGHT"], long_half,
           spoke_gap, scripted, drawn, scripted - drawn,
           int(round(1000.0 * (short_half - sd["signs"]["STOP_LINE_CM"])
                     / sd["speeds"]["V_CRUISE"])),
           int(round(1000.0 * (short_half - g["CORNER_R"]
                               - sd["signs"]["STOP_LINE_CM"])
                     / sd["speeds"]["V_CRUISE"]))))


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
        self.cum = [0.0]
        for p in self.pieces:
            self.cum.append(self.cum[-1] + p.length)
        self.length = self.cum[-1]
        if check:
            for i in range(len(self.pieces) - 1):
                a = self.pieces[i]
                b = self.pieces[i + 1]
                pa = a.point(a.length)
                pb = b.point(0.0)
                gap = math.hypot(pa[0] - pb[0], pa[1] - pb[1])
                kink = abs(_wrap180(b.heading(0.0) - a.heading(a.length)))
                if gap > 1e-6 or kink > self.JOIN_EPS_DEG:
                    raise ValueError(
                        "%s: pieces %d/%d do not join smoothly (gap %.6f cm, "
                        "kink %.6f deg). A car on a line cannot get round that "
                        "without a pivot." % (name, i, i + 1, gap, kink))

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


# ==========================================================================
# THE MAT
# ==========================================================================

class Mat(object):
    """The reconstructed mat, in cm, origin = hub centre, +x east, +y north.

    Built once from config. Every length here is config's; the only arithmetic
    is halving and subtracting the corner radius.
    """

    def __init__(self, sd):
        g = sd["geometry"]
        self.hw = g["OUTER_W"] / 2.0          # 50.7 -- see geometry_warning()
        self.hh = g["OUTER_H"] / 2.0
        self.r = g["CORNER_R"]
        self.lh = self.hw - self.r            # half the long straight
        self.sh = self.hh - self.r            # half the short straight
        self.nodes = sd["nodes"]

        # --- the rim: a closed rounded rectangle, walked CLOCKWISE from N.
        # Clockwise means top edge east, right side south, bottom edge west,
        # left side north -- the direction both cops patrol.
        hw, hh, r, lh, sh = self.hw, self.hh, self.r, self.lh, self.sh
        self.rim = Path([
            Line((0.0, hh), (lh, hh)),
            Arc((lh, sh), r, 90.0, -90.0),
            Line((hw, sh), (hw, -sh)),
            Arc((lh, -sh), r, 0.0, -90.0),
            Line((lh, -hh), (-lh, -hh)),
            Arc((-lh, -sh), r, -90.0, -90.0),
            Line((-hw, -sh), (-hw, sh)),
            Arc((-lh, sh), r, 180.0, -90.0),
            Line((-lh, hh), (0.0, hh)),
        ], "rim")
        self.perimeter = self.rim.length

        # --- rim coordinates of the landmarks, clockwise from N.
        self.C_N = 0.0
        self.C_E_FILLET_N = lh + self._arc + sh - r      # (hw,  r)
        self.C_E_FILLET_S = lh + self._arc + sh + r      # (hw, -r)
        self.C_S = self.perimeter / 2.0
        self.C_W_FILLET_S = self.C_S + (lh + self._arc + sh - r)
        self.C_W_FILLET_N = self.C_S + (lh + self._arc + sh + r)

    @property
    def _arc(self):
        return self.r * math.pi / 2.0

    # -- rim traversal ------------------------------------------------------

    def rim_pieces(self, start, direction, length):
        """The stretch of rim from arc-length `start`, `direction` +1 clockwise
        / -1 counter-clockwise, for `length` cm. Wraps as many times as asked:
        a robber running flat out covers more than one lap."""
        out = []
        pos = start % self.perimeter
        left = length
        guard = 0
        while left > 1e-9:
            guard += 1
            if guard > 400:
                raise ValueError("rim_pieces: runaway")
            i, ss = self.rim._locate(pos if direction > 0 else
                                     (pos if pos > 0 else self.perimeter))
            piece = self.rim.pieces[i]
            if direction > 0:
                take = min(left, piece.length - ss)
                if take > 1e-9:
                    out.append(piece.sub(ss, ss + take))
                    left -= take
                pos = (pos + max(take, 1e-9)) % self.perimeter
            else:
                take = min(left, ss)
                if take > 1e-9:
                    out.append(piece.sub(ss - take, ss).reversed())
                    left -= take
                pos = (pos - max(take, 1e-9)) % self.perimeter
        return out

    def rim_path(self, start, direction, length, name):
        return Path(self.rim_pieces(start, direction, length), name)

    def rim_coord(self, x, y):
        s, _d = self.rim.project(x, y)
        return s

    # -- the cross road -----------------------------------------------------

    def fillet(self, ns, ew, into_hub):
        """One of the four E/W fillets, as a quarter arc of radius CORNER_R
        tangent to the rim's long side and to the horizontal road.

        ns  +1 north half, -1 south half.   ew  +1 east end, -1 west end.
        into_hub True  -> rim to spoke (the cop turning in off the rim)
                 False -> spoke to rim (the cop running out onto the rim)

        This is the piece the OUTER_W conflict lives in: it meets the rim at
        (+-hw, +-CORNER_R) and the road at (+-lh, 0), so it never touches the
        E/W NODES at (+-hw, 0) at all. Those nodes are where config's 1-D
        arithmetic puts the junction; a real fillet cannot reach them.
        """
        c = (ew * self.lh, ns * self.r)
        a_rim = 0.0 if ew > 0 else 180.0            # rim tangent point
        a_road = -90.0 if ns > 0 else 90.0          # road tangent point
        if into_hub:
            a0, a1 = a_rim, a_road
        else:
            a0, a1 = a_road, a_rim
        sweep = _wrap180(a1 - a0)
        # Both ends of a quarter fillet are 90 deg apart; pick the sweep that
        # stays inside the mat (towards the hub side of the rim).
        if abs(abs(sweep) - 90.0) > 1e-9:
            raise ValueError("fillet is not a quarter arc")
        return Arc(c, self.r, a0, sweep)

    def horizontal(self, x0, x1):
        return Line((x0, 0.0), (x1, 0.0))

    def vertical(self, y0, y1):
        return Line((0.0, y0), (0.0, y1))

    def tee_corner(self, node, from_deg, to_deg):
        """A rounded corner at N or S, radius CORNER_R.

        N and S are SQUARE tees on the mat -- there is no fillet there. Every
        turn the script makes at one is a pivot, EXCEPT inside the coarse
        pursuit legs, which are single FOLLOW steps that the choreography
        nonetheless routes round a corner. A square corner would snap the nose
        through ninety degrees in one frame, which is exactly the thing the
        trace exists to not do, so the sim rounds it. IT IS AN APPROXIMATION,
        it is reported as one, and on the mat that turn costs a pivot the
        script has not budgeted for.
        """
        nx, ny = node
        # centre lies CORNER_R off both tangent lines, on the turn's inside.
        fx, fy = math.cos(math.radians(from_deg)), math.sin(math.radians(from_deg))
        tx, ty = math.cos(math.radians(to_deg)), math.sin(math.radians(to_deg))
        cross = fx * ty - fy * tx                    # +1 left turn, -1 right
        side = 1.0 if cross > 0 else -1.0
        # inward normal of the incoming leg
        inx, iny = -fy * side, fx * side
        cx = nx - fx * self.r + inx * self.r
        cy = ny - fy * self.r + iny * self.r
        a0 = math.degrees(math.atan2((ny - fy * self.r) - cy,
                                     (nx - fx * self.r) - cx))
        return Arc((cx, cy), self.r, a0, 90.0 * side)


# ==========================================================================
# ROUTES -- choreography, read off the step labels. Not decisions.
# ==========================================================================

class Lazy(object):
    """A segment that cannot be built until the run reaches it -- the u-turn,
    which starts wherever the car is standing when the table says to turn."""

    def __init__(self, fn, note):
        self.fn = fn
        self.note = note


def build_routes(mat, sd):
    """One ordered list of segments per role. Segment 0 is where the role
    starts; each PIVOT step in the table hands over to the next one, so
    len(segments) - 1 MUST equal the role's pivot count. That equality is
    asserted at load: it is the check that the routes here still describe the
    table that is actually flashed.
    """
    lh, sh, hh, r = mat.lh, mat.sh, mat.hh, mat.r
    P = mat.perimeter
    routes = {}

    # ---- COP1: N -> east along the top -> down the right side -> fillet west
    #      into the E spoke -> hub -> pivot right -> north to N -> pivot right
    #      back onto the rim. Clockwise, twice.  (gen_script._cop_circuit)
    def cop1_lap(tag):
        return Path(
            mat.rim_pieces(mat.C_N, +1, mat.C_E_FILLET_N - mat.C_N)
            + [mat.fillet(+1, +1, True)]
            # the horizontal road continues WEST through the hub: a car whose
            # timing overshoots C does not stop there, the line carries on.
            + [mat.horizontal(lh, -lh)],
            "COP1 " + tag)

    cop1_pursuit_south = Path(
        [mat.vertical(0.0, -sh),
         mat.tee_corner((0.0, -hh), 270.0, 0.0)]          # south -> east
        + mat.rim_pieces(mat.C_S - r, -1, 2.0 * P),
        "COP1 P2 hub -> S -> rim counter-clockwise")

    def cop1_after_uturn(state):
        """P4 u-turns and P5 'cuts through hub to trap 2'. From wherever the
        car stands: back round the rim clockwise to N, in at N, straight down
        the vertical road through the hub to S, out east along the bottom."""
        c = mat.rim_coord(state.x, state.y)
        to_n = (P - r - c) % P                # up to the N corner's tangent
        return Path(
            mat.rim_pieces(c, +1, to_n)
            + [mat.tee_corner((0.0, hh), 0.0, 270.0)]     # east -> south
            + [mat.vertical(sh, -sh)]
            + [mat.tee_corner((0.0, -hh), 270.0, 0.0)]    # south -> east
            + mat.rim_pieces(mat.C_S - r, -1, 2.0 * P),
            "COP1 P5 rim -> N -> hub -> S -> rim")

    routes[0] = [
        cop1_lap("L1 rim+fillet+spoke"),
        Path([mat.vertical(0.0, hh)], "COP1 L1 A11 spoke out to N"),
        cop1_lap("L2 rim+fillet+spoke"),
        cop1_pursuit_south,
        Lazy(cop1_after_uturn, "P5 route depends on where P4 happens"),
    ]

    # ---- COP2: the exact 180 degree mirror. S -> west along the bottom -> up
    #      the left side -> fillet east into the W spoke -> hub -> pivot right
    #      -> south to S -> pivot right. Also clockwise.
    def cop2_lap(tag, run_on):
        pieces = (mat.rim_pieces(mat.C_S, +1, mat.C_W_FILLET_S - mat.C_S)
                  + [mat.fillet(-1, -1, True)]
                  + [mat.horizontal(-lh, lh)])
        if run_on:
            # After [BREAK OFF] cop 2 has NO pivot left in the table: it keeps
            # going east, fillets onto the rim SOUTHBOUND -- with the patrol
            # direction, closing from behind -- and stays on the rim to the end.
            pieces += ([mat.fillet(-1, +1, False)]
                       + mat.rim_pieces(mat.C_E_FILLET_S, +1, 2.0 * P))
        return Path(pieces, "COP2 " + tag)

    routes[1] = [
        cop2_lap("L1 rim+fillet+spoke", False),
        Path([mat.vertical(0.0, -hh)], "COP2 L1 A11 spoke out to S"),
        cop2_lap("L2 rim+fillet+spoke, then the pursuit", True),
    ]

    # ---- the robbers: parked off-road on the bank, straight south onto the
    #      bottom rim, then opposite ways round it until arrested.
    bx = sd["bank"]["ROB1_X"]
    c_exit1 = mat.rim_coord(bx, -hh)
    routes[2] = [None, mat.rim_path(c_exit1, +1, 2.0 * P, "ROB1 rim clockwise")]

    bx2 = sd["bank"]["ROB2_X"]
    c_exit2 = mat.rim_coord(bx2, -hh)
    routes[3] = [None,
                 mat.rim_path(c_exit2, -1, 2.0 * P, "ROB2 rim counter-clockwise")]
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
        # measurements, not state
        self.max_off_road = 0.0
        self.notes = []


class Player(object):
    """Integrates all four roles at the robot's own loop period."""

    def __init__(self, sd, table, labels):
        self.sd = sd
        self.T = table
        self.labels = labels
        self.mat = Mat(sd)
        self.routes = build_routes(self.mat, sd)

        sp = sd["speeds"]
        self.pct_v = {sp["PCT_STOP"]: sp["V_STOP"], sp["PCT_SLOW"]: sp["V_SLOW"],
                      sp["PCT_CRUISE"]: sp["V_CRUISE"], sp["PCT_FAST"]: sp["V_FAST"]}
        self.v_fast = sp["V_FAST"]
        self.bar = sd["robot"]["BAR_AHEAD_OF_AXIS"]
        self.pivot_dps = sd["turning"]["PIVOT_RATE_DPS"]
        #: Yaw ceiling while DRIVING. The tightest curve on the mat is the
        #: corner radius, so line-following at v needs v / CORNER_R; that is
        #: the physical ceiling and it is what the follower is allowed.
        self.corner_r = sd["geometry"]["CORNER_R"]
        self.loop_ms = sd["follow"]["LOOP_MS"]

        self.agents = []
        st = sd["start"]
        for role in range(4):
            if role == 0:
                bar_xy, deg = st["COP1_BAR"], float(st["COP1_HEADING_DEG"])
            elif role == 1:
                bar_xy, deg = st["COP2_BAR"], float(st["COP2_HEADING_DEG"])
            else:
                bar_xy, deg = None, float(st["ROBBER_HEADING_DEG"])
            if bar_xy is not None:
                # config places a cop by its SENSOR BAR; the axis is behind it.
                ux, uy = self._u(deg)
                x = bar_xy[0] - self.bar * ux
                y = bar_xy[1] - self.bar * uy
                seg = self.routes[role][0]
                cursor, _d = seg.project(bar_xy[0], bar_xy[1])
            else:
                axis = st["ROB1_AXIS"] if role == 2 else st["ROB2_AXIS"]
                x, y = float(axis[0]), float(axis[1])
                cursor = 0.0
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
                    "times. robot/script.py and the routes in sim/script_sim.py "
                    "no longer describe the same demo."
                    % (ROLE_NAMES[role], n_piv, n_seg))
            if len(self.labels[role]) != self.T["step_count"](role):
                raise ValueError(
                    "role %s: robot/script.py has %d steps, the generator makes "
                    "%d. robot/script.py is stale -- run python3 -m sim.gen_script."
                    % (ROLE_NAMES[role], self.T["step_count"](role),
                       len(self.labels[role])))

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

    # -- one tick -----------------------------------------------------------

    def tick(self, t_ms, dt_s):
        for ag in self.agents:
            i = self.T["step_at"](ag.role, t_ms)
            if ag.prev_step is not None and i != ag.prev_step:
                if self.T["step_kind"](ag.role, ag.prev_step) == self.T["KIND_PIVOT"]:
                    self._hand_over(ag)
            ag.prev_step = i
            if i < 0:
                continue
            k = self.T["step_kind"](ag.role, i)
            if k == self.T["KIND_PIVOT"]:
                sign = -1.0 if self.T["step_arg"](ag.role, i) > 0 else 1.0
                ag.deg = (ag.deg + sign * self.pivot_dps * dt_s) % 360.0
            elif k == self.T["KIND_CREEP"]:
                v = self.speed_of(ag.role, i)
                ux, uy = self._u(ag.deg)
                ag.x += v * dt_s * ux
                ag.y += v * dt_s * uy
                ag.s += v * dt_s
            elif k == self.T["KIND_FOLLOW"]:
                self._follow(ag, self.speed_of(ag.role, i), dt_s)
            # HOLD and DONE: motors off.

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
        """Line following, as a chase.

        The cursor is the scripted odometer -- it advances at the commanded
        speed whatever the car manages. The car drives at the commanded speed
        toward the cursor point and stops BAR_AHEAD_OF_AXIS short of it. On a
        straight that reproduces the road exactly; at a dead end the cursor
        stops and the car rolls up and holds; after a pivot that left it off
        the line it converges, losing the ground the correction costs.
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


def mat_block(mat, sd):
    """The drawing, in the shape docs/script_trace_schema.md fixes."""
    tc = sd["trace"]
    n = int(tc["ARC_POINTS"])

    outer = []
    for piece in mat.rim.pieces:
        if isinstance(piece, Line):
            outer.append([_r(piece.x0), _r(piece.y0)])
        else:
            for k in range(n):
                p = piece.point(piece.length * k / float(n))
                outer.append([_r(p[0]), _r(p[1])])
    outer.append(list(outer[0]))

    nodes = sd["nodes"]
    # cross_h runs W..C..E, ending on the E and W NODES. The fillets are in the
    # driven route but cannot be drawn inside this polyline: a quarter fillet of
    # radius CORNER_R meets the rim at (+-hw, +-CORNER_R) and never touches
    # (+-hw, 0). That is the OUTER_W conflict again, showing up in the drawing.
    # The two interior points are the fillet tangent points, where the road
    # actually stops being straight.
    cross_h = [[_r(nodes["W"][0]), 0.0], [_r(-mat.lh), 0.0],
               [_r(mat.lh), 0.0], [_r(nodes["E"][0]), 0.0]]
    cross_v = [[0.0, _r(nodes["S"][1])], [0.0, _r(nodes["N"][1])]]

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
            "nodes": {k: [_r(v[0]), _r(v[1])] for k, v in nodes.items()
                      if k in ("C", "N", "S", "E", "W")},
            "bank": bank, "signs": signs}


def simulate(sd=None, table=None, labels=None):
    """Play the table back and return the trace dict. Touches no disk.

    This is the importable entry point: `from sim.script_sim import simulate`
    gets the whole trace in memory without a file ever existing.
    """
    return run(sd, table, labels)[0]


def run(sd=None, table=None, labels=None):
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

    ply = Player(sd, table, labels)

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
            agents.append({"x": _r(ag.x), "y": _r(ag.y),
                           "deg": _r(ag.deg % 360.0), "step": i,
                           "kind": kind, "v": _r(v)})
        frames.append({"t_ms": t_ms, "agents": agents})

    trace = {
        "meta": {
            "total_ms": total,
            "dt_ms": dt_ms,
            "n_frames": n_frames,
            "source": SOURCE,
            "provisional": True,
            "geometry_warning": geometry_warning(sd),
        },
        "mat": mat_block(ply.mat, sd),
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


def findings(trace, ply, sd, table):
    """Everything the run learned that a frame trace cannot say by itself.

    None of it is a config edit and none of it is applied: this is a rehearsal
    reporting what the flashed table does on the reconstructed mat.
    """
    out = []
    frames = trace["frames"]
    tl = sd["timeline"]
    radius = tl["CAPTURE_RADIUS_CM"]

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

    # --- the hub meet (M5), which is the graded one.
    hub_r = sd["geometry"]["CORNER_R"]
    arrive = []
    for role in (0, 1):
        first = None
        for fr in frames:
            if fr["t_ms"] >= table["BREAKOUT_MS"]:
                break
            if math.hypot(fr["agents"][role]["x"], fr["agents"][role]["y"]) <= hub_r:
                first = fr["t_ms"]
                break
        arrive.append(first)
    out.append("hub meet: cop 1 inside CORNER_R of the hub at t=%s ms, cop 2 at "
               "t=%s ms (SYNC_TOLERANCE_MS %d)"
               % (arrive[0], arrive[1], sd["test"]["SYNC_TOLERANCE_MS"]))

    # --- and what that meet costs, because both cops over-drive the approach
    # by the same amount from opposite spokes and the sim models no contact.
    close, close_t = float("inf"), -1
    for fr in frames:
        if fr["t_ms"] > table["BREAKOUT_MS"]:
            break
        d = _dist(fr["agents"][0], fr["agents"][1])
        if d < close:
            close, close_t = d, fr["t_ms"]
    out.append("closest the two cops come during patrol: %.1f cm at t=%d ms "
               "(bodies are robot.LEN %.1f cm long; NO CONTACT IS MODELLED, so "
               "a gap under that is two cars in the same place)"
               % (close, close_t, sd["robot"]["LEN"]))

    scripted, drawn = fillet_overdrive(sd)
    out.append("E/W approach over-drive %.2f cm per lap (scripted %.3f, road "
               "%.3f) -- this is what the excursions below are made of"
               % (scripted - drawn, scripted, drawn))

    for ag in ply.agents:
        out.append("%s: worst gap between the car and the line it is following "
                   "%.2f cm (the follower converging after an over-driven leg "
                   "or a pivot, not clock drift)"
                   % (ROLE_NAMES[ag.role], ag.max_off_road))
    return out


APPROXIMATIONS = [
    "The E/W FILLETS are drawn as true quarter arcs of radius CORNER_R, "
    "tangent to the rim's short side at (+-OUTER_W/2, +-CORNER_R) and to the "
    "horizontal road at (+-(OUTER_W/2 - CORNER_R), 0). They therefore never "
    "touch the E and W NODES, exactly as config says ('nothing passes exactly "
    "through E or W'). The script's approach legs are measured to those nodes "
    "anyway, which is the over-drive in meta.geometry_warning.",

    "Every leg that follows a CREEP+PIVOT runs turning.CREEP_CM (5.5 cm) long. "
    "The creep exists to put the wheel axis on the junction, which leaves the "
    "sensor bar 5.5 cm along the new road -- and gen_script measures the next "
    "leg from the junction, not from the bar. Not fixed here; it is a "
    "generator/config question. It does NOT accumulate across laps: the spoke "
    "out to the rim always runs into the dead end at N or S and the car waits "
    "there, so every lap restarts from the same junction.",

    "ROBBER_PIVOT_MS is 1000 ms, which at the calibrated PIVOT_RATE_DPS of 100 "
    "deg/s is a 100 degree swing, not 90. The robbers leave the bank 10 degrees "
    "past square and the follower pulls them back onto the rim. turning."
    "TURN_90_MS (900 ms) is the value that would turn a right angle.",

    "EVERY LEG AFTER [BREAK OFF] IS COARSE BY DESIGN -- gen_script says so. "
    "They are plain 'drive this fast for this long' with no landmark in them, "
    "so the routes here are read off the leg LABELS (cop 1 turns against the "
    "patrol to meet ROB1 head-on at the top-left; cop 2 stays with the patrol "
    "and closes from behind; cop 1 then cuts through the hub to the "
    "bottom-right). Distances along those routes are consequences, not "
    "intentions, and this is the part to refine against the real mat.",

    "Two of the coarse pursuit legs turn 90 degrees at N or S inside a single "
    "FOLLOW step, with no pivot budgeted. N and S are square tees on the mat; "
    "the sim rounds those corners with radius CORNER_R so the nose sweeps "
    "instead of snapping. On the mat each one costs JUNCTION_BRAKE_MS + "
    "TURN_90_MS that the timeline has not paid for.",

    "The bank's north gap is the one untaped number, so the box is placed from "
    "start.ROB1_AXIS and bank.ROBBER_FROM_TOP -- the axis is what the driving "
    "depends on, and placing the box from it means the drawn building and the "
    "cars parked in it cannot disagree.",

    "The bank exit leaves each robber BAR_AHEAD_OF_AXIS short of the rim: "
    "bank.BAR_TRIGGER_RUN (13.5 cm) walks the SENSOR BAR onto the line, which "
    "is the trigger, and the pivot then turns about the axis 5.5 cm behind it. "
    "The follower pulls them onto the rail over the first few centimetres of "
    "the run. On the mat that is a sensor-terminated pivot finding the road, "
    "and how well it works is a mat question, not a sim one.",

    "Line-following lateral error, wheel slip, battery sag and radio loss are "
    "NOT modelled. Neither is the e-stop. This measures the TABLE on an assumed "
    "mat; it is not a prediction of a run.",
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
        mat_keys = ["outer", "cross_h", "cross_v", "nodes", "bank", "signs"]
        for i, k in enumerate(mat_keys):
            v = trace["mat"][k]
            if k in ("outer", "signs"):
                fh.write('  "%s": [\n' % k)
                fh.write(",\n".join("   " + j(e) for e in v))
                fh.write("\n  ]")
            else:
                fh.write('  "%s": %s' % (k, j(v)))
            fh.write(",\n" if i < len(mat_keys) - 1 else "\n")
        fh.write(" },\n")
        fh.write(' "roles": %s,\n' % j(trace["roles"]))
        fh.write(' "steps": [\n')
        fh.write(",\n".join("  " + j(s) for s in trace["steps"]))
        fh.write("\n ],\n")
        fh.write(' "frames": [\n')
        fh.write(",\n".join("  " + j(f) for f in trace["frames"]))
        fh.write("\n ]\n}\n")


def main():
    ap = argparse.ArgumentParser(
        description="Play robot/script.py back over the mat and write the "
                    "frame trace described by docs/script_trace_schema.md.")
    ap.add_argument("--out", default=OUT_PATH, help="where to write the trace")
    ap.add_argument("--no-write", action="store_true",
                    help="simulate and report, write nothing")
    args = ap.parse_args()

    sd = load_cfg()
    table = load_table()
    trace, ply = run(sd, table)

    print("Scripted-demo playback  --  sim/script_sim.py")
    print()
    print("!" * 78)
    warn = trace["meta"]["geometry_warning"]
    line = ""
    for word in warn.split():
        if len(line) + len(word) + 1 > 76:
            print("! " + line)
            line = word
        else:
            line = (line + " " + word).strip()
    if line:
        print("! " + line)
    print("!" * 78)
    print()

    m = trace["meta"]
    print("  source        %s (the table that gets flashed)" % m["source"])
    print("  total         %d ms   dt %d ms   frames %d   internal tick %d ms"
          % (m["total_ms"], m["dt_ms"], m["n_frames"], sd["follow"]["LOOP_MS"]))
    print("  mat           rim %.1f x %.1f cm, corner r %.1f, perimeter %.2f "
          "(PROVISIONAL)"
          % (sd["geometry"]["OUTER_W"], sd["geometry"]["OUTER_H"],
             sd["geometry"]["CORNER_R"], ply.mat.perimeter))
    print("  steps         %d total" % len(trace["steps"]))
    for role in range(4):
        n = table["step_count"](role)
        piv = len([1 for i in range(n)
                   if table["step_kind"](role, i) == table["KIND_PIVOT"]])
        print("     %-5s %2d steps, %2d pivots, %d ms, %d route segments"
              % (ROLE_NAMES[role], n, piv, table["role_total_ms"](role),
                 len(ply.routes[role])))
    print()
    print("  WHAT THE PLAYBACK MEASURED (assumed geometry throughout)")
    for f in findings(trace, ply, sd, table):
        print("    - %s" % f)
    print()
    print("  APPROXIMATED, AND WHY")
    for i, a in enumerate(APPROXIMATIONS):
        line = ""
        first = True
        for word in a.split():
            if len(line) + len(word) + 1 > 70:
                print("    %s %s" % ("-" if first else " ", line))
                first = False
                line = word
            else:
                line = (line + " " + word).strip()
        if line:
            print("    %s %s" % ("-" if first else " ", line))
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
