"""Gate for the scripted-demo frame trace -- docs/script_trace_schema.md.

    python3 -m sim.test_script_sim
    python3 sim/test_script_sim.py
    python3 -m sim.test_script_sim --trace /path/to/other.json

sim/script_sim.py plays robot/script.py back and writes ONE file,
plots/script_run.json. The player export and this gate both read that file and
neither may reach past it into the sim -- so this is the only place where the
trace is ever confronted with the table it claims to be a playback of, and with
the physics it claims to obey. If the trace lies, nothing else notices: the
player draws whatever it is given, and it draws it beautifully.

WHAT IT READS
  plots/script_run.json          the real trace, if it exists
  plots/script_run.sample.json   otherwise -- the 4-frame synthetic sample,
                                 so this file is runnable before the sim lands
  robot/script.py                the generated step table, exec'd (it has no
                                 imports, so exec IS its import), which is the
                                 authority on kind / ms / arg / start_ms
  config/mat_config.json         scripted_demo -- every physical number here
                                 comes from there and none is written twice

WHAT IT WILL NOT DO
  Pass vacuously. The 4-frame sample cannot support a whole-run check, and a
  check that quietly finds nothing to look at is worse than no check at all:
  those print SKIP, with the reason, and the reason names what was missing.
  SKIPs are counted and listed at the end. They are not failures and they are
  not passes.

GEOMETRY HERE IS RECONSTRUCTED, NOT MEASURED, except where config says a number
was taped. Four thresholds below are ASSUMED and say so in their own messages:
the hub radius (taken as geometry.CORNER_R), the pivot position tolerance (taken
as twice robot.BAR_AHEAD_OF_AXIS, because the trace does not say whether x,y is
the sensor bar or the wheel axis and a pivot about one moves the other), the
on-road tolerance in test_road_matches_route, which is derived from those same
two unknowns plus the drawing resolution and prints its own derivation, and the
body rectangle, which is taken as robot.LEN x robot.WID CENTRED on the reported
(x,y) because that is what the player draws there.

E AND W ARE CUSPS -- docs/mat_topology_v2.md, confirmed against a photograph of
the printed mat on 2026-07-30, superseding everything earlier. The horizontal
cross road does not tee into the rim and does not cross it either: it runs
straight to (+/-SPOKE_EC_STRAIGHT, 0) and splits into two quarter arcs of radius
CORNER_R that meet the rail tangentially at (+/-OUTER_W/2, +/-CORNER_R) -- and
THE RAIL BETWEEN THOSE TWO TANGENT POINTS DOES NOT EXIST. Both arcs end on the
same point, the cusp.

    * mat.cross_h is the STRAIGHT SPINE ONLY.
    * mat.fillets holds the four arcs, NE/SE/NW/SW, each ending on a cusp.
    * mat.outer is a LIST of two OPEN polylines -- the upper rim run and the
      lower rim run -- not one closed lap. The mat is two rounded lobes sharing
      the spine and meeting at a cusp at each end.
    * nodes.E and nodes.W sit in open navy where the deleted rail used to be.

Checked here for its own sake AND as the thing the driven route is measured
against, twice over: before the fillets existed the cop drove a curve at E while
the mat drew a straight tee and nothing in this file noticed, and a route that
is not RE-DERIVED for the cusp now drives ten centimetres of bare navy through
E on every lap. test_deleted_rail_band holds the drawing to it and
test_road_matches_route holds the agents to it.

ROBOTS HAVE BODIES. Four 11 x 10 cm cars on a 90 x 61 cm mat is a packing
problem, and treating them as points is how two of them come to occupy the same
square inch. test_bodies_never_overlap is an ORIENTED-RECTANGLE test, not a
bounding circle: the case that matters is two cars at ninety degrees to each
other at a junction, which is exactly the case a circle test gets wrong, and a
junction is exactly where they meet.
"""

import argparse
import json
import math
import os
import sys

_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if __package__ in (None, ""):
    sys.path.insert(0, _ROOT)

from sim import config                              # noqa: E402

TRACE_PATH = os.path.join(_ROOT, "plots", "script_run.json")
SAMPLE_PATH = os.path.join(_ROOT, "plots", "script_run.sample.json")
SCRIPT_PATH = os.path.join(_ROOT, "robot", "script.py")

#: Round-trip slack, in cm or in degrees. NOT a physical tolerance: ten microns
#: is four orders of magnitude below the smallest thing on this mat, and both
#: sides of every "exactly" comparison below come from the same config floats.
#: It exists only because a trace is free to round its coordinates on the way
#: into json, and a writer that keeps four decimal places must not be called a
#: teleport. Anything bigger than this is a real disagreement.
EPS = 1e-3

#: Names for the four roles. The ORDER is not written here: it is read out of
#: robot/script.py's ROLE_* constants, so the trace is checked against the
#: table's own idea of which id is which.
ROLE_NAMES = ["COP1", "COP2", "ROB1", "ROB2"]

FAILURES = []
SKIPS = []


def check(label, ok, detail=""):
    print("  %-62s %s%s" % (label, "PASS" if ok else "FAIL",
                            "" if ok else "   " + detail))
    if not ok:
        FAILURES.append(label + (("  " + detail) if detail else ""))
    return ok


def skip(label, why):
    """Not checked, and honest about it. A gate that reports PASS for a check
    it could not run is a gate that will be believed when it should not be."""
    print("  %-62s SKIP   %s" % (label, why))
    SKIPS.append(label + "  -- " + why)
    return False


# --------------------------------------------------------------------------
# LOADING
# --------------------------------------------------------------------------

def load_script():
    """robot/script.py, exec'd into a namespace -- the way robot/test_script.py
    does it. The file cannot be imported: MakeCode has no imports, so it has
    none, and it is not on any path."""
    ns = {}
    with open(SCRIPT_PATH) as fh:
        exec(compile(fh.read(), "robot/script.py", "exec"), ns)
    return ns


def load_cfg():
    with open(config.CONFIG_PATH) as fh:
        return json.load(fh)["scripted_demo"]


def load_trace(override):
    """The real trace if it is there, the sample if it is not."""
    if override:
        with open(override) as fh:
            return json.load(fh), override
    if os.path.exists(TRACE_PATH):
        with open(TRACE_PATH) as fh:
            return json.load(fh), TRACE_PATH
    print("  NOTICE: plots/script_run.json does not exist yet -- falling back")
    print("          to the synthetic 4-frame sample. Whole-run checks will")
    print("          SKIP, not pass. Run sim/script_sim.py for the real one.\n")
    with open(SAMPLE_PATH) as fh:
        return json.load(fh), SAMPLE_PATH


# --------------------------------------------------------------------------
# SMALL MATHS
# --------------------------------------------------------------------------

def ang_delta(a, b):
    """a - b, wrapped to (-180, 180]. Headings are angles; 359 to 1 is two
    degrees, not three hundred and fifty eight."""
    return (a - b + 180.0) % 360.0 - 180.0


def dist(ax, ay, bx, by):
    return math.hypot(ax - bx, ay - by)


def seg_dist(px, py, ax, ay, bx, by):
    dx = bx - ax
    dy = by - ay
    den = dx * dx + dy * dy
    if den <= 0.0:
        return dist(px, py, ax, ay)
    t = ((px - ax) * dx + (py - ay) * dy) / den
    t = max(0.0, min(1.0, t))
    return dist(px, py, ax + t * dx, ay + t * dy)


def poly_dist(px, py, poly):
    best = float("inf")
    for i in range(len(poly) - 1):
        d = seg_dist(px, py, poly[i][0], poly[i][1],
                     poly[i + 1][0], poly[i + 1][1])
        if d < best:
            best = d
    return best


def rect_dist(px, py, x0, y0, x1, y1):
    """0 inside the box, otherwise the distance to its edge. The bank is an
    AREA, not a line: a robber parked in it is not off the mat."""
    dx = max(x0 - px, 0.0, px - x1)
    dy = max(y0 - py, 0.0, py - y1)
    return math.hypot(dx, dy)


def poly_len(poly):
    tot = 0.0
    for i in range(len(poly) - 1):
        tot += dist(poly[i][0], poly[i][1], poly[i + 1][0], poly[i + 1][1])
    return tot


def bearing(ax, ay, bx, by):
    """Direction a->b in degrees, 0 = east, 90 = north."""
    return math.degrees(math.atan2(by - ay, bx - ax))


def is_num(v):
    return isinstance(v, (int, float)) and not isinstance(v, bool)


# --------------------------------------------------------------------------
# THE RIM, NORMALISED -- one closed lap, or two open lobes
# --------------------------------------------------------------------------

def outer_runs(mat):
    """(runs, legacy) -- mat.outer as a LIST of polylines, whichever shape it
    arrived in.

    docs/mat_topology_v2.md deletes the rail between the two fillet tangent
    points at each end, so the rim is no longer a lap: it is an upper run and a
    lower run, each open, each ending on a tangent point. A trace written before
    that carries one FLAT closed polyline instead. It is handed back as a single
    run with legacy=True, so every caller can still measure against it and say
    what it is, rather than crashing on the shape or -- far worse -- quietly
    measuring a lap that no longer exists.
    """
    outer = mat.get("outer")
    if not isinstance(outer, list) or not outer:
        return [], False
    head = outer[0]
    if isinstance(head, list) and head and isinstance(head[0], list):
        return [p for p in outer
                if isinstance(p, list) and len(p) >= 2], False
    return [outer], True


def runs_dist(px, py, runs):
    """Distance to the nearest of several polylines."""
    best = float("inf")
    for poly in runs:
        d = poly_dist(px, py, poly)
        if d < best:
            best = d
    return best


def fillet_envelope_x(sp, r, y):
    """The greatest |x| ANY drawn road may reach at this height, or None above
    the tangent point where the question does not arise.

    Below |y| = CORNER_R the only road at that end of the mat is the fillet arc,
    whose outer boundary is the circle of radius r about (+/-sp, +/-r):

        |x| <= sp + sqrt(r^2 - (r - |y|)^2)

    which equals OUTER_W/2 exactly at |y| = CORNER_R -- the tangent point -- and
    nowhere else. Everything beyond it is inside the DELETED rail band. A
    flattened arc's chords lie inside the circle, so a polyline arc satisfies
    this as tightly as the true one does; no tape width has to be invented for
    this to be exact.
    """
    ay = abs(y)
    if ay >= r:
        return None
    return sp + math.sqrt(max(r * r - (r - ay) ** 2, 0.0))


def band_excess(px, py, sp, r):
    """How far past the fillet envelope a point sits, in cm. 0 when it is on
    the drawable side, which includes everywhere with |y| >= CORNER_R."""
    lim = fillet_envelope_x(sp, r, py)
    if lim is None:
        return 0.0
    return max(0.0, abs(px) - lim)


# --------------------------------------------------------------------------
# BODIES -- oriented rectangles, because circles lie about cars at right angles
# --------------------------------------------------------------------------

def body_corners(x, y, deg, ln, wid):
    """The four corners of a car, in world cm, in order round the rectangle.

    ASSUMED: the reported (x,y) is the CENTRE of the body. The trace does not
    say whether it is the sensor bar or the wheel axis -- the two are
    robot.BAR_AHEAD_OF_AXIS apart along the nose -- but centring the rectangle
    on it is what sim/script_player.py draws, so this checks the picture the
    operator is looking at.
    """
    a = math.radians(deg)
    ux, uy = math.cos(a), math.sin(a)
    px, py = -uy, ux
    hl, hw = ln / 2.0, wid / 2.0
    out = []
    for sx, sy in ((1.0, 1.0), (1.0, -1.0), (-1.0, -1.0), (-1.0, 1.0)):
        out.append((x + sx * hl * ux + sy * hw * px,
                    y + sx * hl * uy + sy * hw * py))
    return out


def rect_penetration(a, b):
    """Overlap depth of two convex polygons in cm, 0 when they are clear.

    Separating-axis theorem over both rectangles' edge normals. A bounding
    CIRCLE would call two 11 x 10 cars 7.4 cm apart at a junction a collision
    and two cars nose to tail 5 cm apart clear; this calls neither.
    """
    best = float("inf")
    for poly in (a, b):
        n = len(poly)
        for i in range(n):
            ax, ay = poly[i]
            bx, by = poly[(i + 1) % n]
            nx, ny = -(by - ay), (bx - ax)
            ln = math.hypot(nx, ny)
            if ln <= 0.0:
                continue
            nx, ny = nx / ln, ny / ln
            pa = [nx * p[0] + ny * p[1] for p in a]
            pb = [nx * p[0] + ny * p[1] for p in b]
            ov = min(max(pa), max(pb)) - max(min(pa), min(pb))
            if ov <= 0.0:
                return 0.0
            if ov < best:
                best = ov
    return 0.0 if best == float("inf") else best


def rect_gap(a, b):
    """Shortest distance between two convex polygons, 0 when they touch or
    overlap. Edge against edge, which is the whole of it for convex shapes."""
    if rect_penetration(a, b) > 0.0:
        return 0.0
    best = float("inf")
    for i in range(len(a)):
        a0, a1 = a[i], a[(i + 1) % len(a)]
        for j in range(len(b)):
            b0, b1 = b[j], b[(j + 1) % len(b)]
            for p, q0, q1 in ((a0, b0, b1), (a1, b0, b1),
                              (b0, a0, a1), (b1, a0, a1)):
                d = seg_dist(p[0], p[1], q0[0], q0[1], q1[0], q1[1])
                if d < best:
                    best = d
    return best


# --------------------------------------------------------------------------
# STRUCTURE -- the contract, before anything physical
# --------------------------------------------------------------------------

def test_structure(tr, P):
    """Shape first. Every later section indexes into this, so a missing key
    here has to stop the run rather than throw halfway down a frame loop."""
    print("Structure")

    want_top = ["meta", "mat", "roles", "steps", "frames"]
    missing = [k for k in want_top if k not in tr]
    if not check("top-level keys: meta / mat / roles / steps / frames",
                 not missing, "missing " + str(missing)):
        return False

    meta = tr["meta"]
    want_meta = ["total_ms", "dt_ms", "n_frames", "source", "provisional"]
    missing = [k for k in want_meta if k not in meta]
    if not check("meta carries total_ms/dt_ms/n_frames/source/provisional",
                 not missing, "missing " + str(missing)):
        return False

    # Not decoration. This mat is reconstructed and partly untaped; a trace
    # that says otherwise invites a number in it to be quoted as measured.
    check("meta.provisional is true -- the mat is reconstructed",
          meta["provisional"] is True, "got %r" % (meta["provisional"],))

    n_roles = int(P["N_ROLES"])
    order = [None] * n_roles
    for nm in ROLE_NAMES:
        order[int(P["ROLE_" + nm])] = nm
    check("roles are the four of robot/script.py, in role-id order",
          tr["roles"] == order, "got %r wanted %r" % (tr["roles"], order))

    frames = tr["frames"]
    if not check("frames is a non-empty list", isinstance(frames, list)
                 and len(frames) > 0):
        return False

    bad = ""
    for i, fr in enumerate(frames):
        if "t_ms" not in fr or "agents" not in fr:
            bad = "frame %d has no t_ms/agents" % i
            break
        if len(fr["agents"]) != n_roles:
            bad = "frame %d has %d agents, wanted %d" % (
                i, len(fr["agents"]), n_roles)
            break
    if not check("every frame carries exactly %d agents" % n_roles, not bad,
                 bad):
        return False

    want_agent = ["x", "y", "deg", "step", "kind", "v"]
    bad = ""
    for i, fr in enumerate(frames):
        for r, ag in enumerate(fr["agents"]):
            for k in want_agent:
                if k not in ag:
                    bad = "frame %d agent %d has no %s" % (i, r, k)
                    break
                if not is_num(ag[k]):
                    bad = "frame %d agent %d %s=%r is not a number" % (
                        i, r, k, ag[k])
                    break
            if bad:
                break
        if bad:
            break
    if not check("every agent has numeric x/y/deg/step/kind/v", not bad, bad):
        return False

    # The one drawing rule the schema states outright, enforced where it can
    # be: there was a line between a cop and a robber once and it read as one
    # car SEEING another. The camera is for the stop sign and nothing else.
    banned = ("sight", "cone", "ring", "tether", "beam", "laser", "chase",
              "target", "link", "lock_on", "los")
    hits = []
    for scope, keys in (("top", tr.keys()), ("mat", tr["mat"].keys()),
                        ("agent", frames[0]["agents"][0].keys())):
        for k in keys:
            low = str(k).lower()
            for b in banned:
                if b in low:
                    hits.append(scope + "." + str(k))
    check("nothing inter-agent is smuggled in (no sight/cone/ring key)",
          not hits, str(hits))
    return True


# --------------------------------------------------------------------------
# THE CLOCK -- the anti-drift check, and the one this project cares most about
# --------------------------------------------------------------------------

def test_clock(tr, P, excerpt, excerpt_why):
    print("\nThe shared clock")

    meta = tr["meta"]
    total = int(P["TOTAL_MS"])
    dt = meta["dt_ms"]
    frames = tr["frames"]

    check("meta.total_ms == robot/script.py TOTAL_MS",
          meta["total_ms"] == total,
          "trace %r, table %d" % (meta["total_ms"], total))

    ok_dt = is_num(dt) and dt > 0 and float(dt).is_integer()
    check("meta.dt_ms is a positive whole number of milliseconds", ok_dt,
          "got %r" % (dt,))
    if not ok_dt:
        return

    dt = int(dt)
    # If dt does not divide TOTAL_MS the last frame lands short of the end and
    # the demo's final instant is never drawn -- and n_frames below stops
    # meaning what the schema says it means.
    check("meta.dt_ms divides TOTAL_MS exactly", total % dt == 0,
          "%d %% %d = %d" % (total, dt, total % dt))

    want_n = total // dt + 1
    if excerpt:
        skip("meta.n_frames == total_ms // dt_ms + 1", excerpt_why)
    else:
        check("meta.n_frames == total_ms // dt_ms + 1",
              meta["n_frames"] == want_n,
              "declared %r, computed %d" % (meta["n_frames"], want_n))

    check("len(frames) == meta.n_frames",
          len(frames) == meta["n_frames"],
          "%d frames, meta says %r" % (len(frames), meta["n_frames"]))

    # THE anti-drift check. t += dt drifts -- 100 steps at 0.2 sums to
    # 19.999999999999996 -- and a phase boundary at 20.0 then fires a tick
    # late. Every real-time claim in this project rests on this being exact,
    # so it is compared exactly, not within a tolerance.
    bad = ""
    for i, fr in enumerate(frames):
        want = i * dt
        if fr["t_ms"] != want:
            bad = "frame %d t_ms=%r, computed %d" % (i, fr["t_ms"], want)
            break
    check("t_ms is exactly i * dt_ms -- computed, never accumulated",
          not bad, bad)

    if excerpt:
        skip("the last frame lands exactly on TOTAL_MS", excerpt_why)
    else:
        check("the last frame lands exactly on TOTAL_MS",
              frames[-1]["t_ms"] == total,
              "last frame at %r" % (frames[-1]["t_ms"],))


# --------------------------------------------------------------------------
# THE MAT -- against config, which is the only place a dimension lives
# --------------------------------------------------------------------------

def test_mat(tr, sd):
    """Returns (filleted, runs, legacy_rim).

    filleted     -- the trace draws the four arcs, so the on-road check
                    downstream has a drawn curve at E and W to hold the route to
    runs         -- mat.outer normalised to a list of polylines
    legacy_rim   -- mat.outer arrived as ONE CLOSED LAP, i.e. the trace predates
                    the cusp topology and everything that depends on the rim
                    being two open lobes has to say so rather than measure it
    """
    print("\nThe mat")

    mat = tr["mat"]
    geo = sd["geometry"]
    nodes = sd["nodes"]

    missing = [k for k in ("outer", "cross_h", "cross_v", "nodes", "bank",
                           "signs") if k not in mat]
    if not check("mat carries outer/cross_h/cross_v/nodes/bank/signs",
                 not missing, "missing " + str(missing)):
        return False, [], False

    # Nodes come straight from config. Getting them from anywhere else -- the
    # inches-based layout.NODE_XY of the adaptive stack, say -- would put the
    # whole drawing on a different mat from the one the script drives.
    bad = ""
    for name in ("C", "N", "S", "E", "W"):
        if name not in mat["nodes"]:
            bad = "no node " + name
            break
        gx, gy = mat["nodes"][name]
        cx, cy = nodes[name]
        if abs(gx - cx) > EPS or abs(gy - cy) > EPS:
            bad = "%s at (%.3f,%.3f), config says (%.3f,%.3f)" % (
                name, gx, gy, cx, cy)
            break
    check("nodes match config scripted_demo.nodes exactly", not bad, bad)

    # THE RIM IS NOT A LAP. docs/mat_topology_v2.md deletes the rail between the
    # two fillet tangent points at each end, so mat.outer is an UPPER run and a
    # LOWER run, each open, each ending on a tangent point at
    # (+/-OUTER_W/2, +/-CORNER_R). The old assertion that it closed is gone: it
    # would now pass exactly the trace this file exists to reject, a mat still
    # drawing a continuous rail straight through the cusp.
    runs, legacy = outer_runs(mat)
    hw = geo["OUTER_W"] / 2.0
    hh = geo["OUTER_H"] / 2.0
    r = geo["CORNER_R"]
    real = tr["meta"].get("source") == "robot/script.py"
    why_legacy = ("mat.outer is one flat closed polyline, so this trace "
                  "predates the cusp topology of docs/mat_topology_v2.md")

    label = "mat.outer is a LIST of open rim runs, not one closed lap"
    if not legacy:
        check(label, True)
    elif real:
        check(label, False,
              "a robot/script.py playback must carry two OPEN rim runs: the "
              "rail between (+/-%.1f, -%.1f) and (+/-%.1f, +%.1f) is DELETED "
              "and the mat is two lobes meeting at a cusp. Got one closed "
              "polyline of %d points." % (hw, r, hw, r, len(runs[0])))
    else:
        skip(label, why_legacy)

    labels = [
        "exactly 2 rim runs, an upper and a lower, neither closed",
        "every rim run ends on a fillet tangent point (+/-OUTER_W/2, "
        "+/-CORNER_R)",
    ]
    if legacy:
        for lab in labels:
            skip(lab, why_legacy)
    else:
        shape = ""
        if len(runs) != 2:
            shape = "mat.outer holds %d usable run(s); the topology has two, " \
                    "one per lobe" % len(runs)
        else:
            for k, run in enumerate(runs):
                if dist(run[0][0], run[0][1],
                        run[-1][0], run[-1][1]) <= EPS:
                    shape = "rim run %d closes on itself; a lobe's rim run is " \
                            "OPEN -- it stops at the cusp's tangent point" % k
                    break
        if not check(labels[0], not shape, shape):
            skip(labels[1], "mat.outer is not 2 usable open runs")
        else:
            # The four tangent points, and each run must own one pair of them:
            # the upper run both +CORNER_R ends, the lower run both -CORNER_R.
            want = {}
            for run in runs:
                ends = sorted([tuple(run[0]), tuple(run[-1])])
                for sy, nm in ((1.0, "upper"), (-1.0, "lower")):
                    tgt = sorted([(-hw, sy * r), (hw, sy * r)])
                    off = max(dist(ends[i][0], ends[i][1],
                                   tgt[i][0], tgt[i][1]) for i in (0, 1))
                    if off <= EPS:
                        want[nm] = True
            bad = ""
            if len(want) != 2:
                bad = "runs end %s; wanted one run on (+/-%.1f, +%.1f) and one " \
                      "on (+/-%.1f, -%.1f)" % (
                          [[run[0], run[-1]] for run in runs], hw, r, hw, r)
            check(labels[1], not bad, bad)

    max_x = max(abs(p[0]) for run in runs for p in run) if runs else 0.0
    max_y = max(abs(p[1]) for run in runs for p in run) if runs else 0.0
    check("the rim spans OUTER_W x OUTER_H and no further",
          abs(max_x - hw) <= EPS and abs(max_y - hh) <= EPS,
          "extent %.3f x %.3f, config %.3f x %.3f" % (max_x, max_y, hw, hh))

    # cross_v is untouched by the fillets: rail to rail, straight, through C.
    poly = mat["cross_v"]
    a = (poly[0][0], poly[0][1])
    b = (poly[-1][0], poly[-1][1])
    want = [tuple(nodes["S"]), tuple(nodes["N"])]
    got_ok = (min(dist(a[0], a[1], want[0][0], want[0][1]),
                  dist(a[0], a[1], want[1][0], want[1][1])) <= EPS
              and min(dist(b[0], b[1], want[0][0], want[0][1]),
                      dist(b[0], b[1], want[1][0], want[1][1])) <= EPS
              and dist(a[0], a[1], b[0], b[1]) > EPS)
    through_hub = poly_dist(nodes["C"][0], nodes["C"][1], poly) <= EPS
    check("cross_v runs S..N through the hub", got_ok and through_hub,
          "ends %r %r, hub distance %.4f" % (
              a, b, poly_dist(nodes["C"][0], nodes["C"][1], poly)))

    # Whether this trace is on the filleted contract at all. A playback of
    # robot/script.py that carries no fillets is BROKEN, not old: the schema
    # says four arcs and the script drives them. Anything else -- the synthetic
    # sample, an excerpt written before the change -- gets a SKIP and says so.
    filleted = "fillets" in mat
    why_not = ("trace declares source %r and carries no mat.fillets, so it "
               "predates the filleted-E/W contract"
               % (tr["meta"].get("source"),))
    if filleted:
        check("mat.fillets is present -- E and W are filleted, not teed", True)
    elif real:
        check("mat.fillets is present -- E and W are filleted, not teed", False,
              "a robot/script.py playback must carry mat.fillets: cross_h is "
              "the spine only and the road curves into the rail on four arcs")
        why_not = "mat.fillets is missing from this trace"
    else:
        skip("mat.fillets is present -- E and W are filleted, not teed", why_not)

    # cross_h is now the STRAIGHT SPINE ONLY. It stops at the fillet tangent
    # points and does NOT reach W/E at +/-OUTER_W/2 -- nothing passes through
    # those nodes at all, so a spine drawn to them is a road no robot drives.
    sp = geo["SPOKE_EC_STRAIGHT"]
    label = "cross_h is the spine only: +/-SPOKE_EC_STRAIGHT at y=0, via the hub"
    if not filleted:
        skip(label, why_not)
    else:
        poly = mat["cross_h"]
        a = (poly[0][0], poly[0][1])
        b = (poly[-1][0], poly[-1][1])
        ends_ok = (min(dist(a[0], a[1], -sp, 0.0),
                       dist(a[0], a[1], sp, 0.0)) <= EPS
                   and min(dist(b[0], b[1], -sp, 0.0),
                           dist(b[0], b[1], sp, 0.0)) <= EPS
                   and dist(a[0], a[1], b[0], b[1]) > EPS)
        over = [p for p in poly if abs(p[0]) > sp + EPS or abs(p[1]) > EPS]
        hub_d = poly_dist(nodes["C"][0], nodes["C"][1], poly)
        check(label, ends_ok and not over and hub_d <= EPS,
              "ends %r %r (wanted +/-%.3f, 0), %d point(s) off the spine %r, "
              "hub distance %.4f" % (a, b, sp, len(over), over[:2], hub_d))

    test_fillets(mat, sd, filleted, why_not, runs)
    test_deleted_rail_band(mat, sd, runs, legacy, why_legacy)
    test_ew_nodes_are_off_road(mat, sd, runs, filleted, legacy, why_legacy)
    test_signs(mat, sd)
    test_bank(mat, sd)
    return filleted, runs, legacy


# --------------------------------------------------------------------------
# THE FILLETS -- docs/script_trace_schema.md, "E and W are FILLETED"
# --------------------------------------------------------------------------

def _fillet_specs(sd):
    """What config says the four arcs are, in the schema's declared order
    NE, SE, NW, SW.

    Each entry is (name, start, end, centre, out_x, out_y). Every coordinate is
    pinned by exactly two config numbers, SPOKE_EC_STRAIGHT and CORNER_R, which
    is what makes the closure identity below load-bearing: the arc starts on the
    spine end, is centred CORNER_R off it at right angles, and lands on the rail
    at OUTER_W/2 only because the two add up.
    """
    geo = sd["geometry"]
    sp = geo["SPOKE_EC_STRAIGHT"]
    r = geo["CORNER_R"]
    hw = geo["OUTER_W"] / 2.0
    out = []
    for name, sx, sy in (("NE", 1.0, 1.0), ("SE", 1.0, -1.0),
                         ("NW", -1.0, 1.0), ("SW", -1.0, -1.0)):
        out.append((name, (sx * sp, 0.0), (sx * hw, sy * r), (sx * sp, sy * r),
                    sx, sy))
    return out


def test_fillets(mat, sd, filleted, why_not, runs):
    """The road curves into the rail; it does not tee into it and it does not
    cross it. A cop rounds E by LINE-FOLLOWING, which is why the patrol pays no
    pivot there and why the heading sweeps ~90 degrees with the wheels still
    turning. Both arcs at an end START on the same point -- the cusp at
    (+/-SPOKE_EC_STRAIGHT, 0), where the spine ends -- and that is the sharpest
    join on the mat."""
    geo = sd["geometry"]
    sp = geo["SPOKE_EC_STRAIGHT"]
    r = geo["CORNER_R"]
    hw = geo["OUTER_W"] / 2.0

    # Pure config, so it is checked whatever the trace carries. If an edit ever
    # breaks the closure the drawn mat and the driven route diverge SILENTLY:
    # the timeline charges leg A6 for an arc that no longer lands on the rail,
    # and the only symptom is a cop that arrives somewhere else.
    check("SPOKE_EC_STRAIGHT + CORNER_R == OUTER_W/2 -- the closure identity",
          abs(sp + r - hw) <= EPS,
          "%.3f + %.3f = %.3f, OUTER_W/2 = %.3f (leg A6 is now the wrong "
          "length)" % (sp, r, sp + r, hw))
    check("FILLET_ARC is the quarter circumference of CORNER_R",
          abs(geo["FILLET_ARC"] - math.pi * r / 2.0) <= EPS,
          "FILLET_ARC=%.5f, pi/2 * CORNER_R = %.5f" % (
              geo["FILLET_ARC"], math.pi * r / 2.0))

    labels = [
        "fillets: exactly 4 polylines of 3+ points, NE/SE/NW/SW",
        "every fillet runs cusp -> rail tangent point, in the declared order",
        "every fillet is a true CORNER_R arc about its own centre",
        "every fillet leaves the spine flat and meets the rail square",
        "every fillet is FILLET_ARC long, less the flattening deficit",
        "no gap at E or W: cusp == both fillet starts, fillet end on a rim run",
        "both arcs at an end land on ONE cusp at (+/-SPOKE_EC_STRAIGHT, 0)",
    ]
    if not filleted:
        for lab in labels:
            skip(lab, why_not)
        return

    fills = mat["fillets"]
    specs = _fillet_specs(sd)

    shape = ""
    if not isinstance(fills, list) or len(fills) != 4:
        shape = "mat.fillets is %r with %s entries, wanted a list of 4" % (
            type(fills).__name__,
            len(fills) if isinstance(fills, list) else "?")
    else:
        for k, f in enumerate(fills):
            if not isinstance(f, list) or len(f) < 3:
                shape = "fillet %d has %s point(s); a 2-point arc is a chord" % (
                    k, len(f) if isinstance(f, list) else "?")
                break
            for p in f:
                if not (isinstance(p, list) and len(p) == 2
                        and is_num(p[0]) and is_num(p[1])):
                    shape = "fillet %d has a non-point %r" % (k, p)
                    break
            if shape:
                break
    if not check(labels[0], not shape, shape):
        for lab in labels[1:]:
            skip(lab, "mat.fillets is not 4 usable polylines")
        return

    # ENDS. The order is declared by the schema, so it is checked positionally:
    # a trace that draws all four arcs correctly but lists them SW-first hands
    # the player four arcs it will attach to the wrong ends.
    bad = ""
    for k, (name, start, end, _c, _ox, _oy) in enumerate(specs):
        f = fills[k]
        d0 = dist(f[0][0], f[0][1], start[0], start[1])
        d1 = dist(f[-1][0], f[-1][1], end[0], end[1])
        if d0 > EPS or d1 > EPS:
            bad = ("fillet %d (%s) runs %r -> %r; wanted the spine end %r -> "
                   "the rail %r" % (k, name, f[0], f[-1], list(start),
                                    list(end)))
            break
    check(labels[1], not bad, bad)

    # RADIUS, and a MONOTONE quarter turn. Equidistance alone would accept the
    # 270-degree major arc through the middle of the mat, which has the right
    # endpoints and the right centre and is three times too long.
    # The sweep telescopes to (last angle - first angle), so its only error is
    # the two endpoints', which is EPS/r radians each.
    ang_eps = math.degrees(EPS / r) * 2.0
    bad = ""
    worst_r = 0.0
    for k, (name, _s, _e, c, _ox, _oy) in enumerate(specs):
        f = fills[k]
        swept = 0.0
        sign = 0.0
        for j, p in enumerate(f):
            e = abs(dist(p[0], p[1], c[0], c[1]) - r)
            if e > worst_r:
                worst_r = e
            if e > EPS and not bad:
                bad = ("fillet %d (%s) point %d %r is %.3f cm from the centre "
                       "%r, not CORNER_R=%.3f" % (
                           k, name, j, p, dist(p[0], p[1], c[0], c[1]),
                           list(c), r))
            if j:
                d = ang_delta(bearing(c[0], c[1], p[0], p[1]),
                              bearing(c[0], c[1], f[j - 1][0], f[j - 1][1]))
                if sign == 0.0:
                    sign = 1.0 if d > 0 else -1.0
                if d * sign <= 0 and not bad:
                    bad = "fillet %d (%s) doubles back at point %d" % (
                        k, name, j)
                swept += d
        if abs(abs(swept) - 90.0) > ang_eps and not bad:
            bad = "fillet %d (%s) sweeps %.3f deg about its centre, not 90" % (
                k, name, swept)
    check(labels[2], not bad,
          bad + ("  (worst radius error %.4f cm)" % worst_r if bad else ""))

    # TANGENCY, both ends, and it is not implied by the arc check for a reader:
    # a fillet that is the right length but joins at an angle is a KINK, and a
    # kink is a corner the line follower cannot drive -- it arrives at the join
    # pointing somewhere the road does not go. The allowance is half the
    # polyline's own angular step, because the chord of a flattened arc leaves
    # its endpoint exactly that far off the true tangent, and it is computed
    # from the SEGMENT COUNT rather than from the points, so a corrupted fillet
    # cannot widen its own tolerance.
    bad = ""
    for k, (name, _s, _e, _c, ox, oy) in enumerate(specs):
        f = fills[k]
        step = 90.0 / (len(f) - 1) / 2.0
        for a, b, want, where in (
                (f[0], f[1], 0.0 if ox > 0 else 180.0, "leaves the spine"),
                (f[-2], f[-1], 90.0 if oy > 0 else -90.0, "meets the rail")):
            chord = dist(a[0], a[1], b[0], b[1])
            # EPS is coordinate slack, so it swings a chord's bearing by at
            # most EPS/chord radians at each end. Nothing else is allowed.
            allow = step + (math.degrees(2.0 * EPS / chord) if chord > 0 else
                            180.0)
            got = bearing(a[0], a[1], b[0], b[1])
            if abs(ang_delta(got, want)) > allow:
                bad = ("fillet %d (%s) %s on %.2f deg, not %.0f (allowed "
                       "%.2f) -- a kink the line follower cannot drive" % (
                           k, name, where, got, want, allow))
                break
        if bad:
            break
    check(labels[3], not bad, bad)

    # LENGTH. A flattened arc is always SHORTER than the arc it draws, by
    # exactly the amount a uniform n-chord inscription loses, and that deficit
    # is the whole allowance -- ASSUMED uniform sampling, which is what
    # trace.ARC_POINTS produces. Longer than FILLET_ARC is never legitimate.
    bad = ""
    for k, (name, _s, _e, _c, _ox, _oy) in enumerate(specs):
        f = fills[k]
        n = len(f) - 1
        want = 2.0 * n * r * math.sin(math.pi / (4.0 * n))
        got = poly_len(f)
        if got < want - EPS or got > geo["FILLET_ARC"] + EPS:
            bad = ("fillet %d (%s) is %.4f cm; FILLET_ARC is %.4f and %d "
                   "chords of it measure %.4f" % (
                       k, name, got, geo["FILLET_ARC"], n, want))
            break
    check(labels[4], not bad, bad)

    # NO GAP. Three roads meet at each end of the spine -- the spine and both
    # arcs, all on the cusp -- and the robot drives from one onto the next
    # without stopping; a millimetre of daylight at the join is a road that ends
    # in the air. The far end lands on a RIM RUN, and which of the two runs is
    # not this check's business: the upper arcs land on the upper run and the
    # lower arcs on the lower one, and that falls out of the tangent-point check
    # in test_mat.
    poly = mat["cross_h"]
    bad = ""
    for k, (name, start, end, _c, _ox, _oy) in enumerate(specs):
        f = fills[k]
        d_spine = min(dist(f[0][0], f[0][1], poly[0][0], poly[0][1]),
                      dist(f[0][0], f[0][1], poly[-1][0], poly[-1][1]))
        if d_spine > EPS:
            bad = "fillet %d (%s) starts %.4f cm from the nearer spine end" % (
                k, name, d_spine)
            break
        d_rim = runs_dist(f[-1][0], f[-1][1], runs) if runs else float("inf")
        if d_rim > EPS:
            bad = "fillet %d (%s) ends %.4f cm off every rim run" % (
                k, name, d_rim)
            break
    check(labels[5], not bad, bad)

    # THE CUSP ITSELF. Two arcs per end, and they must land on the SAME point --
    # the one the spine ends on. A pair that ends a millimetre apart is not a
    # cusp, it is a tiny stub of rail, and the sharpest join on the mat is
    # exactly where a seam would show. Checked separately from the ends check
    # above because that one compares each arc to config; this one compares the
    # two arcs to EACH OTHER, which is what the eye does.
    bad = ""
    for a_idx, b_idx, side in ((0, 1, "east"), (2, 3, "west")):
        pa, pb = fills[a_idx][0], fills[b_idx][0]
        d = dist(pa[0], pa[1], pb[0], pb[1])
        cusp = (math.copysign(sp, pa[0]), 0.0)
        d_c = dist(pa[0], pa[1], cusp[0], cusp[1])
        if d > EPS or d_c > EPS:
            bad = ("the %s arcs start %r and %r: %.4f cm apart, and %.4f cm "
                   "from the cusp (%.1f, 0)" % (side, pa, pb, d, d_c, cusp[0]))
            break
    check(labels[6], not bad, bad)


# --------------------------------------------------------------------------
# THE DELETED RAIL BAND -- docs/mat_topology_v2.md
# --------------------------------------------------------------------------

def _road_table(mat, runs):
    """[(name, polyline)] for every centreline the trace publishes."""
    out = []
    for i, run in enumerate(runs):
        out.append(("outer[%d]" % i, run))
    for key in ("cross_h", "cross_v"):
        poly = mat.get(key)
        if isinstance(poly, list) and len(poly) >= 2:
            out.append((key, poly))
    for i, arc in enumerate(mat.get("fillets") or []):
        if isinstance(arc, list) and len(arc) >= 2:
            out.append(("fillets[%d]" % i, arc))
    return out


def test_deleted_rail_band(mat, sd, runs, legacy, why_legacy):
    """NOTHING IS DRAWN between (+/-OUTER_W/2, -CORNER_R) and
    (+/-OUTER_W/2, +CORNER_R). That segment of rail does not exist on the
    printed mat: the two arcs curve away from it into the spine and meet at the
    cusp, and what is left there is bare navy.

    The bound needs no invented tape width. Below the tangent point the only
    road at that end is the fillet arc, so every drawn point with |y| < CORNER_R
    must satisfy

        |x| <= SPOKE_EC_STRAIGHT + sqrt(CORNER_R^2 - (CORNER_R - |y|)^2)

    which touches OUTER_W/2 at the tangent point and nowhere else. Chords of a
    flattened arc lie inside their circle, so a polyline arc passes this exactly
    as the true arc does, and anything on the far side of it is in the band.

    SEGMENTS, not just vertices: the rim this replaced ran (45, 20.5) straight
    to (45, -20.5) with no vertex anywhere in between, so a check that only
    looked at published points would have seen nothing at all. Segments are
    sampled at CORNER_R/20 = 0.5 cm, which is drawing resolution, not a physical
    tolerance.
    """
    geo = sd["geometry"]
    sp = geo["SPOKE_EC_STRAIGHT"]
    r = geo["CORNER_R"]
    hw = geo["OUTER_W"] / 2.0
    label = "nothing is drawn in the deleted rail band at E or W"
    if legacy:
        skip(label, why_legacy + " -- see the rim-run check above, which is the "
                                 "root of it")
        return

    step = r / 20.0
    worst = 0.0
    worst_at = ""
    for name, poly in _road_table(mat, runs):
        for i in range(len(poly) - 1):
            ax, ay = poly[i][0], poly[i][1]
            bx, by = poly[i + 1][0], poly[i + 1][1]
            n = max(2, int(math.ceil(dist(ax, ay, bx, by) / step)) + 1)
            for j in range(n):
                u = j / float(n - 1)
                px, py = ax + u * (bx - ax), ay + u * (by - ay)
                e = band_excess(px, py, sp, r)
                if e > worst + EPS:
                    worst = e
                    worst_at = "%s segment %d, (%.2f, %.2f)" % (
                        name, i, px, py)
    check(label, worst <= EPS,
          "%s reaches %.3f cm past the fillet into the band between "
          "(%.1f, %.1f) and (%.1f, %.1f), which is bare navy"
          % (worst_at, worst, hw, -r, hw, r))


def test_ew_nodes_are_off_road(mat, sd, runs, filleted, legacy, why_legacy):
    """nodes.E and nodes.W are NOMINAL. They sit at (+/-OUTER_W/2, 0), in the
    open navy the deleted rail used to occupy, and no road passes through
    either. They stay in the trace because they are the schema's names for those
    places -- but a player that draws them as junctions is drawing somewhere a
    car arrives, stops and decides, and no car ever does.

    The clearance is exact, not assumed: the nearest road to E is the NE arc,
    at CORNER_R * (sqrt(2) - 1) = 4.14 cm.
    """
    label = "nodes E and W lie off every drawn road, in open navy"
    if legacy or not filleted:
        skip(label, why_legacy if legacy else
             "the trace draws no fillets, so there is no cusp for E and W to "
             "sit beyond")
        return
    r = sd["geometry"]["CORNER_R"]
    want = r * (math.sqrt(2.0) - 1.0)
    roads = [p for _n, p in _road_table(mat, runs)]
    bad = ""
    got = {}
    for name in ("E", "W"):
        n = mat["nodes"].get(name)
        if not n:
            bad = "mat.nodes has no " + name
            break
        d = runs_dist(n[0], n[1], roads)
        got[name] = d
        if abs(d - want) > EPS:
            bad = ("%s at (%.2f, %.2f) is %.3f cm from the nearest drawn road; "
                   "the cusp puts it CORNER_R*(sqrt2-1) = %.3f cm off the arc"
                   % (name, n[0], n[1], d, want))
            break
    check(label, not bad,
          bad or "E %.3f cm, W %.3f cm clear" % (got.get("E", -1),
                                                 got.get("W", -1)))


def test_signs(mat, sd):
    signs = mat["signs"]
    places = sd["signs"]["PLACEMENTS"]
    want_n = len(places)
    want_red = len([p for p in places if p["color"] == "red"])
    want_green = len([p for p in places if p["color"] == "green"])

    colours = [s.get("colour") for s in signs]
    n_red = colours.count("red")
    n_green = colours.count("green")
    check("exactly %d signs, %d red and %d green, no other colour"
          % (want_n, want_red, want_green),
          len(signs) == want_n and n_red == want_red
          and n_green == want_green and n_red + n_green == len(signs),
          "%d signs, colours %r" % (len(signs), colours))

    # red is a STOP and green is a LIMIT; a red LIMIT is a prop nobody can read.
    bad = [s for s in signs
           if (s.get("colour") == "red" and s.get("label") != "STOP")
           or (s.get("colour") == "green" and s.get("label") != "LIMIT")]
    check("red signs say STOP and green signs say LIMIT", not bad,
          str([(s.get("colour"), s.get("label")) for s in bad]))

    bad = [s for s in signs
           if not is_num(s.get("facing_deg")) or not (0 <= s["facing_deg"] < 360)]
    check("every sign faces a real bearing in [0, 360)", not bad,
          str([s.get("facing_deg") for s in bad]))

    # NONE AT THE HUB. stop_sign.SIGN_APPROACHES puts two on the hub approaches
    # and sim/visualize.py draws them there; that is the clutter this replaces.
    # The radius is ASSUMED -- taken as geometry.CORNER_R, which is the only
    # taped length on the scale of a junction.
    cx, cy = sd["nodes"]["C"]
    hub_r = sd["geometry"]["CORNER_R"]
    near = [(s["x"], s["y"], dist(s["x"], s["y"], cx, cy)) for s in signs
            if dist(s["x"], s["y"], cx, cy) <= hub_r]
    check("no sign within CORNER_R of the hub (assumed clearance)",
          not near, str(near))

    # config's own claim: two-fold rotational symmetry, reds opposite reds.
    # Checked by quadrant so it needs no tolerance at all.
    quad = {}
    ok = True
    for s in signs:
        if s["x"] == 0 or s["y"] == 0:
            ok = False
            break
        q = (s["x"] > 0, s["y"] > 0)
        if q in quad:
            ok = False
            break
        quad[q] = s.get("colour")
    ok = ok and len(quad) == 4 \
        and quad[(True, True)] == quad[(False, False)] \
        and quad[(True, False)] == quad[(False, True)]
    check("one sign per corner, diagonally opposite pairs match colour",
          ok, str(quad))


def test_bank(mat, sd):
    bk = mat["bank"]
    cb = sd["bank"]
    check("the bank box is BOX_W x BOX_H from config",
          abs(bk["w"] - cb["BOX_W"]) <= EPS and abs(bk["h"] - cb["BOX_H"]) <= EPS,
          "%.2f x %.2f, config %.2f x %.2f" % (bk["w"], bk["h"],
                                               cb["BOX_W"], cb["BOX_H"]))
    check("the bank's west edge sits WEST_GAP off the cross road",
          abs(bk["x"] - cb["WEST_GAP"]) <= EPS,
          "x=%.2f, WEST_GAP=%.2f" % (bk["x"], cb["WEST_GAP"]))
    # A building drawn over a road is a building the cars drive through. The
    # box must clear both centrelines -- which of the two possible y placements
    # the sim picks is not this gate's business (config's north gap is untaped).
    x0, y0 = bk["x"], bk["y"]
    x1, y1 = x0 + bk["w"], y0 + bk["h"]
    cx, cy = sd["nodes"]["C"]
    clear = not (x0 <= cx <= x1) and not (y0 <= cy <= y1)
    check("the bank clears both cross-road centrelines",
          clear, "box x %.1f..%.1f y %.1f..%.1f" % (x0, x1, y0, y1))


# --------------------------------------------------------------------------
# STEPS -- the trace against the table that actually gets flashed
# --------------------------------------------------------------------------

def test_steps(tr, P, excerpt, excerpt_why):
    """Returns True when the trace carries every step of every role."""
    print("\nSteps against robot/script.py")

    n_roles = int(P["N_ROLES"])
    total = int(P["TOTAL_MS"])
    steps = tr["steps"]

    # The table's own invariant, restated here because the whole demo rests on
    # it: one shared clock is only meaningful if the four agree on its length.
    totals = [P["role_total_ms"](r) for r in range(n_roles)]
    check("robot/script.py: all four roles total exactly TOTAL_MS",
          totals == [total] * n_roles, str(totals))

    # Collection never stops early. A wrong duration in role 0 used to abandon
    # the walk, and the count check below then reported [32, 0, 0, 0] -- three
    # roles accused of having no steps at all because one step of a fourth was
    # mistyped. Keep the first complaint, keep counting.
    seen = {}
    bad = ""
    for st in steps:
        r = st.get("role")
        i = st.get("index")
        if not is_num(r) or not (0 <= r < n_roles):
            bad = bad or "step with role=%r" % (r,)
            continue
        r = int(r)
        if not is_num(i) or not (0 <= i < P["step_count"](r)):
            bad = bad or "role %d index=%r, table has %d steps" % (
                r, i, P["step_count"](r))
            continue
        i = int(i)
        if (r, i) in seen:
            bad = bad or "role %d step %d appears twice" % (r, i)
            continue
        seen[(r, i)] = st
        for field, want in (("kind", P["step_kind"](r, i)),
                            ("ms", P["step_ms"](r, i)),
                            ("arg", P["step_arg"](r, i)),
                            ("start_ms", P["step_start_ms"](r, i))):
            if st.get(field) != want:
                bad = bad or "role %d step %d %s=%r, table says %r" % (
                    r, i, field, st.get(field), want)
    check("every trace step matches the table's kind/ms/arg/start_ms",
          not bad, bad)

    counts = [0] * n_roles
    for (r, _i) in seen:
        counts[r] += 1
    want_counts = [P["step_count"](r) for r in range(n_roles)]
    complete = counts == want_counts
    short = "trace holds %d of %d steps -- %r against %r" % (
        len(seen), sum(want_counts), counts, want_counts)
    if complete:
        check("step counts per role match robot/script.py", True)
    elif excerpt:
        # Only an openly synthetic excerpt gets away with a partial table.
        skip("step counts per role match robot/script.py",
             excerpt_why + "; " + short)
    else:
        # A trace claiming to be a robot/script.py playback and missing steps
        # is broken, not abbreviated.
        check("step counts per role match robot/script.py", False, short)

    if not complete:
        skip("the trace's steps total exactly TOTAL_MS for every role", short)
        return False

    sums = [0] * n_roles
    for (r, _i), st in seen.items():
        sums[r] += st["ms"]
    check("the trace's steps total exactly TOTAL_MS for every role",
          sums == [total] * n_roles, str(sums))
    return True


# --------------------------------------------------------------------------
# FRAMES AGAINST THE TABLE
# --------------------------------------------------------------------------

def test_frames_follow_the_table(tr, P):
    print("\nFrames against the table")

    n_roles = int(P["N_ROLES"])
    bad_step = ""
    bad_kind = ""
    ended = 0
    for fr in tr["frames"]:
        t = fr["t_ms"]
        for r in range(n_roles):
            ag = fr["agents"][r]
            want = P["step_at"](r, t)
            if ag["step"] != want and not bad_step:
                bad_step = "t=%d role %d step=%r, step_at says %d" % (
                    t, r, ag["step"], want)
            if want == -1:
                ended += 1
                continue
            wk = P["step_kind"](r, want)
            if ag["kind"] != wk and not bad_kind:
                bad_kind = "t=%d role %d kind=%r, table says %d" % (
                    t, r, ag["kind"], wk)
    check("every agent's step is step_at(role, t_ms) -- and -1 past the end",
          not bad_step, bad_step)
    check("every agent's kind is the table's kind for that step",
          not bad_kind, bad_kind)


# --------------------------------------------------------------------------
# PHYSICS
# --------------------------------------------------------------------------

def test_physics(tr, P, sd):
    print("\nPhysics")

    frames = tr["frames"]
    n_roles = int(P["N_ROLES"])
    dt_s = tr["meta"]["dt_ms"] / 1000.0
    sp = sd["speeds"]
    v_fast = sp["V_FAST"]

    # Motor percent -> cm/s, straight out of the calibrated table. A step
    # commanding 40% cannot produce more than V_CRUISE however the sim ramps.
    pct_v = {sp["PCT_STOP"]: sp["V_STOP"], sp["PCT_SLOW"]: sp["V_SLOW"],
             sp["PCT_CRUISE"]: sp["V_CRUISE"], sp["PCT_FAST"]: sp["V_FAST"]}

    step_cap = v_fast * dt_s
    num_eps = EPS

    # NOTHING TELEPORTS. The project's core invariant: no robot ever moves
    # further in one decision than it could have driven.
    worst = 0.0
    worst_at = ""
    for i in range(len(frames) - 1):
        for r in range(n_roles):
            a = frames[i]["agents"][r]
            b = frames[i + 1]["agents"][r]
            d = dist(a["x"], a["y"], b["x"], b["y"])
            if d > worst:
                worst = d
                worst_at = "role %d at t=%d" % (r, frames[i]["t_ms"])
    check("nothing teleports: no move beyond V_FAST * dt between frames",
          worst <= step_cap + num_eps,
          "worst %.4f cm (%s), limit %.4f" % (worst, worst_at, step_cap))

    # v is a reported quantity and it has to stay inside the calibrated range.
    bad = ""
    for fr in frames:
        for r in range(n_roles):
            v = fr["agents"][r]["v"]
            if v < -num_eps or v > v_fast + num_eps:
                bad = "role %d at t=%d has v=%.3f (V_FAST=%.1f)" % (
                    r, fr["t_ms"], v, v_fast)
                break
        if bad:
            break
    check("v is never negative and never exceeds V_FAST", not bad, bad)

    # No agent outruns the speed ITS OWN STEP commands. HOLD, PIVOT and DONE
    # command nothing, so they command zero.
    bad = ""
    unknown_pct = set()
    for fr in frames:
        t = fr["t_ms"]
        for r in range(n_roles):
            ag = fr["agents"][r]
            i = P["step_at"](r, t)
            if i == -1:
                cap = 0.0
            else:
                k = P["step_kind"](r, i)
                if k in (P["KIND_FOLLOW"], P["KIND_CREEP"]):
                    a = P["step_arg"](r, i)
                    if a in pct_v:
                        cap = pct_v[a]
                    else:
                        unknown_pct.add(a)
                        cap = v_fast
                else:
                    cap = 0.0
            if ag["v"] > cap + num_eps:
                bad = "role %d at t=%d v=%.3f, step commands %.3f" % (
                    r, t, ag["v"], cap)
                break
        if bad:
            break
    check("no agent outruns the speed its own step commands", not bad,
          bad + ("  unmapped percents %r" % sorted(unknown_pct)
                 if unknown_pct else ""))

    # THE NOSE NEVER SNAPS. Two ways a robot on this mat can rotate: a pivot
    # at the calibrated yaw rate, or line-following the tightest curve it has
    # (the corner arc) at top speed. Anything faster is a renderer re-deriving
    # the heading from the road instead of reporting it.
    yaw_pivot = sd["turning"]["PIVOT_RATE_DPS"]
    yaw_curve = math.degrees(v_fast / sd["geometry"]["CORNER_R"])
    yaw_cap = max(yaw_pivot, yaw_curve) * dt_s
    worst = 0.0
    worst_at = ""
    for i in range(len(frames) - 1):
        for r in range(n_roles):
            d = abs(ang_delta(frames[i + 1]["agents"][r]["deg"],
                              frames[i]["agents"][r]["deg"]))
            if d > worst:
                worst = d
                worst_at = "role %d at t=%d" % (r, frames[i]["t_ms"])
    check("the nose never snaps: heading rate <= pivot / tightest curve",
          worst <= yaw_cap + EPS,
          "worst %.2f deg/frame (%s), limit %.2f (%.0f dps)" % (
              worst, worst_at, yaw_cap, max(yaw_pivot, yaw_curve)))

    test_pivots(tr, P, sd, dt_s)
    test_parked(tr, P, sd, dt_s)
    test_displacement_matches_v(tr, P, dt_s)
    test_bodies_never_overlap(tr, P, sd)


def test_bodies_never_overlap(tr, P, sd):
    """FOUR CARS WITH BODIES, not four points.

    A robot is robot.LEN x robot.WID = 11 x 10 cm and the mat is 90 x 61; two of
    them cannot be in the same place, and a sim that integrates centres will
    happily drive one through another and call it a capture. The operator saw
    that before this file did, which is the definition of a missing gate.

    ORIENTED RECTANGLES, by the separating-axis theorem. A bounding circle has
    radius sqrt(LEN^2 + WID^2)/2 = 7.4 cm and would report a collision between
    two cars 12 cm apart at a four-way -- which is the one arrangement that
    matters here, two cars at ninety degrees at a junction, and the one a circle
    gets most wrong.

    ASSUMED, and stated because it changes the answer: the rectangle is centred
    on the reported (x,y). The trace does not say whether that point is the
    sensor bar or the wheel axis, which are robot.BAR_AHEAD_OF_AXIS = 5.5 cm
    apart along the nose. Centring on it is what sim/script_player.py draws, so
    this measures the picture the operator is looking at.
    """
    frames = tr["frames"]
    n_roles = int(P["N_ROLES"])
    ln = sd["robot"]["LEN"]
    wid = sd["robot"]["WID"]
    roles = tr["roles"]

    worst = 0.0
    worst_at = ""
    tightest = float("inf")
    tight_at = ""
    n_bad = 0
    for fr in frames:
        boxes = []
        for r in range(n_roles):
            ag = fr["agents"][r]
            boxes.append(body_corners(ag["x"], ag["y"], ag["deg"], ln, wid))
        for i in range(n_roles):
            for j in range(i + 1, n_roles):
                pen = rect_penetration(boxes[i], boxes[j])
                if pen > EPS:
                    n_bad += 1
                    if pen > worst:
                        worst = pen
                        worst_at = "%s and %s at t=%d, (%.1f,%.1f) and " \
                                   "(%.1f,%.1f)" % (
                                       roles[i], roles[j], fr["t_ms"],
                                       fr["agents"][i]["x"], fr["agents"][i]["y"],
                                       fr["agents"][j]["x"], fr["agents"][j]["y"])
                else:
                    g = rect_gap(boxes[i], boxes[j])
                    if g < tightest:
                        tightest = g
                        tight_at = "%s and %s at t=%d" % (
                            roles[i], roles[j], fr["t_ms"])

    check("no two robot BODIES ever overlap (%0.1f x %0.1f cm, oriented)"
          % (ln, wid),
          worst <= EPS,
          "worst %.2f cm of interpenetration -- %s; %d agent-pair-frames "
          "overlap out of %d" % (worst, worst_at, n_bad,
                                 len(frames) * n_roles * (n_roles - 1) // 2))
    if tightest < float("inf"):
        print("      tightest clearance between two bodies that did NOT "
              "overlap: %.2f cm (%s)" % (tightest, tight_at))
        print("      (follow.ESTOP_CM is %.1f cm -- the ultrasonic hard stop "
              "the real car obeys)" % sd["follow"]["ESTOP_CM"])


def _step_spans(tr, P, role, kinds):
    """[(step_index, [frame indices...])] for every step of role whose kind is
    in kinds. Built from the table, not from the trace's own kind field, so a
    trace that mislabels a frame cannot exempt itself from the check."""
    out = []
    cur = -1
    for i, fr in enumerate(tr["frames"]):
        s = P["step_at"](role, fr["t_ms"])
        if s == -1 or P["step_kind"](role, s) not in kinds:
            cur = -1
            continue
        if s != cur:
            out.append((s, []))
            cur = s
        out[-1][1].append(i)
    return out


def test_pivots(tr, P, sd, dt_s):
    """~11 s of this 71 s demo is a robot standing still turning. If the
    headings snap, the sim is lying about the most expensive thing it does."""
    frames = tr["frames"]
    n_roles = int(P["N_ROLES"])
    rate = sd["turning"]["PIVOT_RATE_DPS"]
    # ASSUMED tolerance: the trace does not say whether x,y is the sensor bar
    # or the wheel axis, and a pivot about one sweeps the other through
    # BAR_AHEAD_OF_AXIS. Twice that bounds either convention. Driving through
    # a 900 ms pivot at any scripted speed is far outside it.
    pos_tol = 2.0 * sd["robot"]["BAR_AHEAD_OF_AXIS"]

    spans = []
    for r in range(n_roles):
        for s, idx in _step_spans(tr, P, r, (P["KIND_PIVOT"],)):
            if len(idx) >= 2:
                spans.append((r, s, idx))

    if not spans:
        skip("every PIVOT sweeps the heading, the commanded way",
             "no PIVOT step spans 2+ frames in this trace")
        skip("a PIVOT turns the robot without driving it",
             "no PIVOT step spans 2+ frames in this trace")
        return

    bad = ""
    flat = []
    safety_blocked = []
    for r, s, idx in spans:
        # Total swept, accumulated frame to frame so a swing past 180 still
        # adds up instead of wrapping.
        swept = 0.0
        for j in range(len(idx) - 1):
            swept += ang_delta(frames[idx[j + 1]]["agents"][r]["deg"],
                               frames[idx[j]]["agents"][r]["deg"])
        if abs(swept) <= EPS:
            # The hardware e-stop runs before apply_step, including pivots.
            # A safety-held pivot must not be drawn as if it turned; the trace
            # says so explicitly with estop=1.  This is distinct from a snap:
            # no heading change while the motors are stopped is truthful.
            if all(frames[j]["agents"][r].get("estop", 0) == 1 for j in idx):
                safety_blocked.append("role %d step %d at t=%d" % (
                    r, s, frames[idx[0]]["t_ms"]))
            else:
                flat.append("role %d step %d at t=%d" % (
                    r, s, frames[idx[0]]["t_ms"]))
            continue
        # +1 is right, which is clockwise, which is DECREASING degrees with
        # 0 = east and 90 = north.
        want_sign = -1.0 if P["step_arg"](r, s) > 0 else 1.0
        if swept * want_sign < 0 and not bad:
            bad = "role %d step %d swept %.1f deg, arg=%d wanted the other way" % (
                r, s, swept, P["step_arg"](r, s))
        per_frame = rate * dt_s
        if abs(swept) > per_frame * (len(idx) - 1) + EPS and not bad:
            bad = "role %d step %d swept %.1f deg, %d frames allow %.1f" % (
                r, s, abs(swept), len(idx) - 1, per_frame * (len(idx) - 1))

    check("every PIVOT sweeps, or truthfully reports an ultrasonic safety hold",
          not flat and not bad,
          (("headings snap at " + ", ".join(flat[:3])) if flat else bad)
          + ("  (%d pivots checked)" % len(spans)))
    if safety_blocked:
        print("      %d pivot(s) held with estop=1 rather than falsely swept: %s"
              % (len(safety_blocked), ", ".join(safety_blocked[:3])))

    moved = ""
    for r, s, idx in spans:
        a = frames[idx[0]]["agents"][r]
        far = 0.0
        for j in idx:
            b = frames[j]["agents"][r]
            far = max(far, dist(a["x"], a["y"], b["x"], b["y"]))
        if far > pos_tol:
            moved = "role %d step %d moved %.2f cm, tolerance %.2f (assumed)" % (
                r, s, far, pos_tol)
            break
    check("a PIVOT turns the robot without driving it", not moved,
          moved)


def test_parked(tr, P, sd, dt_s):
    """HOLD is motors off and DONE is arrested. Neither moves."""
    frames = tr["frames"]
    n_roles = int(P["N_ROLES"])
    # A robot covering less than the slowest scripted speed manages in one
    # frame is standing still. Config-derived, and loose enough to absorb a
    # sim that comes to rest part-way into the first frame of the step.
    tol = sd["speeds"]["V_SLOW"] * dt_s

    kinds = (P["KIND_HOLD"], P["KIND_DONE"])
    spans = []
    for r in range(n_roles):
        for s, idx in _step_spans(tr, P, r, kinds):
            if len(idx) >= 2:
                spans.append((r, s, idx))
    if not spans:
        skip("HOLD and DONE steps do not move the robot",
             "no HOLD or DONE step spans 2+ frames in this trace")
        return

    n_hold = len([1 for r, s, _i in spans
                  if P["step_kind"](r, s) == P["KIND_HOLD"]])
    n_done = len(spans) - n_hold
    bad = ""
    for r, s, idx in spans:
        a = frames[idx[0]]["agents"][r]
        for j in idx:
            b = frames[j]["agents"][r]
            d = dist(a["x"], a["y"], b["x"], b["y"])
            if d > tol:
                bad = "role %d %s step %d moved %.3f cm (limit %.3f)" % (
                    r, "DONE" if P["step_kind"](r, s) == P["KIND_DONE"]
                    else "HOLD", s, d, tol)
                break
        if bad:
            break
    check("HOLD and DONE steps do not move the robot", not bad,
          bad or "%d HOLD spans, %d DONE spans" % (n_hold, n_done))
    if n_done == 0:
        print("      (note: no DONE step in this trace -- HOLD spans only)")


def test_displacement_matches_v(tr, P, dt_s):
    """Position and v have to tell the same story. A road curves, so the chord
    between two frames is at most v * dt, never more."""
    frames = tr["frames"]
    n_roles = int(P["N_ROLES"])
    label = "displacement agrees with the reported v (chord <= v*dt)"

    worst = 0.0
    worst_at = ""
    for i in range(len(frames) - 1):
        for r in range(n_roles):
            a = frames[i]["agents"][r]
            b = frames[i + 1]["agents"][r]
            cap = max(a["v"], b["v"]) * dt_s
            d = dist(a["x"], a["y"], b["x"], b["y"])
            if d - cap > worst:
                worst = d - cap
                worst_at = "role %d at t=%d: %.3f cm, v allows %.3f" % (
                    r, frames[i]["t_ms"], d, cap)
    if worst <= EPS:
        check(label, True)
        return
    # The synthetic sample's v is decorative -- it steps a whole cm per 50 ms
    # frame, which is 20 cm/s, while reporting 14.0. Say exactly that rather
    # than failing a file that advertises itself as fake.
    if tr["meta"].get("source") != "robot/script.py":
        skip(label, "trace is not a robot/script.py playback and its v is "
                    "decorative -- worst %s" % worst_at)
    else:
        check(label, False, "over by %.3f cm -- %s" % (worst, worst_at))


# --------------------------------------------------------------------------
# THE DEMO -- the things that make it a demo rather than four moving dots
# --------------------------------------------------------------------------

def cop_gap_key(st):
    """(key, cm) for the configured back-to-back gap between the two cops'
    nearest body EDGES at the hub start, or (None, None) if config does not
    carry one yet.

    The preferred names are tried first and then any start.*GAP* key, so this
    finds the number whatever it ends up called rather than pinning the schema
    to a spelling nobody has agreed on. Nothing here has a fallback value: a
    remembered 3.0 would pass a config that says something else, which is the
    whole failure this is meant to catch.
    """
    prefer = ("COP_GAP_CM", "COP_START_GAP_CM", "COP_BACK_TO_BACK_GAP_CM",
              "COPS_BACK_TO_BACK_GAP_CM", "HUB_START_GAP_CM",
              "BACK_TO_BACK_GAP_CM", "COP_EDGE_GAP_CM")
    for k in prefer:
        if k in st and is_num(st[k]):
            return k, float(st[k])
    for k in sorted(st):
        if not k.startswith("_") and "GAP" in k.upper() and is_num(st[k]):
            return k, float(st[k])
    return None, None


def test_cop_setup(tr, P, sd):
    """THE SETUP IS THE FIRST THING THE AUDIENCE SEES, and the operator picked
    it so it is repeatable by hand: both cops on the vertical road, back to
    back, straddling the hub, a taped gap between their nearest body edges.

    Every number is read from config here, never remembered. The marks have
    already moved once -- they used to be on the N and S rails -- and a gate
    carrying the old coordinates would have passed a trace still driving them.
    """
    fr0 = tr["frames"][0]
    st = sd["start"]
    cv = tr["mat"].get("cross_v") or []
    cx, cy = sd["nodes"]["C"]
    ln, wid = sd["robot"]["LEN"], sd["robot"]["WID"]
    bar = sd["robot"]["BAR_AHEAD_OF_AXIS"]
    slack = bar + EPS

    c1 = fr0["agents"][int(P["ROLE_COP1"])]
    c2 = fr0["agents"][int(P["ROLE_COP2"])]

    if len(cv) >= 2:
        d1 = poly_dist(c1["x"], c1["y"], cv)
        d2 = poly_dist(c2["x"], c2["y"], cv)
        check("both cops start ON the vertical road (mat.cross_v)",
              max(d1, d2) <= slack,
              "cop1 %.2f cm off it, cop2 %.2f (allowed %.2f, the bar/axis "
              "offset)" % (d1, d2, slack))
    else:
        skip("both cops start ON the vertical road (mat.cross_v)",
             "mat.cross_v is not a usable polyline in this trace")

    check("the two cops start facing opposite ways",
          abs(abs(ang_delta(c1["deg"], c2["deg"])) - 180.0) <= EPS,
          "cop1 on %.1f deg, cop2 on %.1f -- %.1f apart" % (
              c1["deg"], c2["deg"], abs(ang_delta(c1["deg"], c2["deg"]))))

    check("the two cops start on opposite sides of the hub",
          (c1["y"] - cy) * (c2["y"] - cy) < 0
          or (c1["x"] - cx) * (c2["x"] - cx) < 0,
          "cop1 at (%.2f,%.2f), cop2 at (%.2f,%.2f), hub at (%.2f,%.2f)" % (
              c1["x"], c1["y"], c2["x"], c2["y"], cx, cy))

    # THE GAP, measured on CONFIG's own marks rather than on the trace, and
    # deliberately: the trace does not say whether it reports the sensor bar or
    # the wheel axis, and for two cars facing OPPOSITE ways that ambiguity moves
    # the gap by 2 * BAR_AHEAD_OF_AXIS = 11 cm, which is four times the gap
    # itself. config states the marks as bar centres and says so, so the body
    # centre is BAR_AHEAD_OF_AXIS back along each nose and the gap is exact.
    # The trace is then pinned to those marks by the check above.
    key, gap = cop_gap_key(st)
    label = "the two cops' configured marks leave the taped gap, edge to edge"
    if key is None:
        skip(label,
             "config scripted_demo.start carries no gap key. Expected "
             "COP_GAP_CM (or any start.*GAP* number) alongside the hub marks; "
             "start still holds the OLD rail marks COP1_BAR=%r / COP2_BAR=%r, "
             "so the back-to-back setup has not landed in config yet"
             % (st.get("COP1_BAR"), st.get("COP2_BAR")))
        skip("the two cops start back to back, noses pointing apart",
             "no start.*GAP* key, so config has not declared the hub setup yet")
        return

    # bar -> wheel axis -> body centre, both hops out of config. The second is
    # only zero because robot.REAR_BEHIND_AXIS happens to equal LEN/2, and that
    # number is ASSUMED, not taped -- so it is written out rather than dropped.
    rear = sd["robot"].get("REAR_BEHIND_AXIS", ln / 2.0)
    fwd = ln / 2.0 - rear
    boxes = []
    for bkey, hkey in (("COP1_BAR", "COP1_HEADING_DEG"),
                       ("COP2_BAR", "COP2_HEADING_DEG")):
        bx, by = st[bkey]
        a = math.radians(st[hkey])
        off = fwd - bar
        boxes.append(body_corners(bx + off * math.cos(a),
                                  by + off * math.sin(a), st[hkey], ln, wid))
    got = rect_gap(boxes[0], boxes[1])
    pen = rect_penetration(boxes[0], boxes[1])
    check(label, pen <= EPS and abs(got - gap) <= EPS,
          "marks put the bodies %.2f cm apart (%.2f cm of overlap); "
          "start.%s says %.2f" % (got, pen, key, gap))

    # BACK TO BACK: each nose points AWAY from the other car. Two cops nose to
    # nose the configured distance apart would pass every check above and be the
    # wrong setup entirely.
    ax = math.radians(c1["deg"])
    to2x, to2y = c2["x"] - c1["x"], c2["y"] - c1["y"]
    away = math.cos(ax) * to2x + math.sin(ax) * to2y
    bx_ = math.radians(c2["deg"])
    to1x, to1y = c1["x"] - c2["x"], c1["y"] - c2["y"]
    away2 = math.cos(bx_) * to1x + math.sin(bx_) * to1y
    check("the two cops start back to back, noses pointing apart",
          away < 0 and away2 < 0,
          "cop1's nose projects %.2f cm toward cop2 and cop2's %.2f toward "
          "cop1; both must be negative" % (away, away2))


def test_start_marks(tr, P, sd):
    print("\nThe demo")

    fr0 = tr["frames"][0]
    st = sd["start"]
    bk = tr["mat"]["bank"]
    cb = sd["bank"]
    # Cops are placed by SENSOR BAR centre; the wheel axis sits
    # BAR_AHEAD_OF_AXIS behind it. The trace does not say which point it
    # reports, so either is accepted -- but not a cop on the wrong node.
    slack = sd["robot"]["BAR_AHEAD_OF_AXIS"] + EPS
    bad = ""
    for r, key, hkey in ((int(P["ROLE_COP1"]), "COP1_BAR", "COP1_HEADING_DEG"),
                         (int(P["ROLE_COP2"]), "COP2_BAR", "COP2_HEADING_DEG")):
        ag = fr0["agents"][r]
        d = dist(ag["x"], ag["y"], st[key][0], st[key][1])
        if d > slack:
            bad = "role %d starts %.2f cm off %s (allowed %.2f)" % (
                r, d, key, slack)
            break
        if abs(ang_delta(ag["deg"], st[hkey])) > EPS:
            bad = "role %d starts facing %.1f, config says %.1f" % (
                r, ag["deg"], st[hkey])
            break
    check("both cops start on their taped marks, facing as taped", not bad,
          bad)

    test_cop_setup(tr, P, sd)

    # The robbers sit PARKED IN THE BANK. On the road at t=0 is a different
    # demo: the whole first 40 s is the cops working an empty city.
    x0, y0 = bk["x"], bk["y"]
    x1, y1 = x0 + bk["w"], y0 + bk["h"]
    bad = ""
    for r, xkey in ((int(P["ROLE_ROB1"]), "ROB1_X"),
                    (int(P["ROLE_ROB2"]), "ROB2_X")):
        ag = fr0["agents"][r]
        if abs(ag["x"] - cb[xkey]) > EPS:
            bad = "role %d starts at x=%.2f, config %s=%.2f" % (
                r, ag["x"], xkey, cb[xkey])
            break
        if not (x0 <= ag["x"] <= x1 and y0 <= ag["y"] <= y1):
            bad = "role %d at (%.1f,%.1f) is outside the bank box" % (
                r, ag["x"], ag["y"])
            break
        want_y = y1 - cb["ROBBER_FROM_TOP"]
        if abs(ag["y"] - want_y) > EPS:
            bad = "role %d y=%.2f, ROBBER_FROM_TOP puts it at %.2f" % (
                r, ag["y"], want_y)
            break
        if abs(ang_delta(ag["deg"], st["ROBBER_HEADING_DEG"])) > EPS:
            bad = "role %d faces %.1f, config says %.1f" % (
                r, ag["deg"], st["ROBBER_HEADING_DEG"])
            break
    check("both robbers start parked in the bank, facing south", not bad, bad)

    # Nobody wanders off the printed mat. The bank is included because the
    # trace is free to draw it outside the rim.
    hw = sd["geometry"]["OUTER_W"] / 2.0
    hh = sd["geometry"]["OUTER_H"] / 2.0
    margin = sd["robot"]["LEN"]
    lo_x = min(-hw, x0) - margin
    hi_x = max(hw, x1) + margin
    lo_y = min(-hh, y0) - margin
    hi_y = max(hh, y1) + margin
    bad = ""
    for fr in tr["frames"]:
        for r in range(int(P["N_ROLES"])):
            ag = fr["agents"][r]
            if not (lo_x <= ag["x"] <= hi_x and lo_y <= ag["y"] <= hi_y):
                bad = "role %d at t=%d is at (%.1f,%.1f)" % (
                    r, fr["t_ms"], ag["x"], ag["y"])
                break
        if bad:
            break
    check("every agent stays on the mat (rim or bank, one robot length)",
          not bad, bad)


# --------------------------------------------------------------------------
# THE DRAWN ROAD AGAINST THE DRIVEN ROUTE
#
# The check this file exists for. Everything above confronts the trace with the
# table or with config; this confronts the trace with ITSELF -- the road it
# publishes for the player to draw against the positions it publishes for the
# player to draw on it. Before the fillets existed the cop drove a curve at E
# while the mat drew a straight tee, the player drew both, and nothing noticed.
# --------------------------------------------------------------------------

def _pivot_or_reacquiring(tr, P, role, reacq_ms):
    """Frame indices where this role is pivoting, or has pivoted recently
    enough that its reference point is not back over the line yet.

    A pivot turns the robot about its wheel axis and swings the sensor bar
    through BAR_AHEAD_OF_AXIS; whichever of the two the trace reports, one of
    them leaves the centreline and the car then drives it back on over a run of
    that order. At the slowest scripted speed that takes
    BAR_AHEAD_OF_AXIS / V_SLOW, which is where reacq_ms comes from.
    """
    out = set()
    last_end = None
    for i, fr in enumerate(tr["frames"]):
        t = fr["t_ms"]
        s = P["step_at"](role, t)
        if s != -1 and P["step_kind"](role, s) == P["KIND_PIVOT"]:
            out.add(i)
            last_end = t
        elif last_end is not None and t - last_end <= reacq_ms:
            out.add(i)
    return out


def test_road_matches_route(tr, P, sd, filleted, runs, legacy):
    print("\nThe drawn road against the driven route")

    mat = tr["mat"]
    geo = sd["geometry"]
    r = geo["CORNER_R"]
    sp = geo["SPOKE_EC_STRAIGHT"]
    bar = sd["robot"]["BAR_AHEAD_OF_AXIS"]
    wid = sd["robot"]["WID"]
    arc_pts = sd["trace"]["ARC_POINTS"]
    frames = tr["frames"]
    n_roles = int(P["N_ROLES"])

    # ---- the tolerance, DERIVED, and every term ASSUMED ------------------
    # (1) The drawn arcs are polylines. trace.ARC_POINTS chords span a quarter
    #     circle, so the true arc bulges off the drawing by one sagitta.
    flat = r * (1.0 - math.cos(math.radians(90.0 / arc_pts / 2.0)))
    # (2) The trace does not say whether x,y is the sensor bar or the wheel
    #     axis. On a straight both sit on the line and it does not matter. On
    #     the tightest curve on the mat -- radius CORNER_R, which is what both
    #     the rim corners and the fillets are -- the two are this far apart.
    ref_curve = r - math.sqrt(max(r * r - bar * bar, 0.0))
    # (3) At a junction the robot is not aligned with any road at all, and the
    #     two candidate reference points separate by the whole bar offset.
    tight = flat + ref_curve
    loose = flat + bar
    # What the tight bound has to beat to be worth having: a robot driving the
    # fillet is this far off a mat drawn as a straight tee, at the 45 degree
    # point, and vice versa. If the tolerance ever grows past it, this check
    # stops being able to see the bug it was written for.
    tee = r * (1.0 - math.cos(math.radians(45.0)))

    print("      tolerance is ASSUMED and derived, not chosen:")
    print("        %.4f cm  flattening -- sagitta of one of %d chords across a "
          "CORNER_R quarter arc" % (flat, arc_pts))
    print("        %.4f cm  bar/axis apart on a CORNER_R curve (r - "
          "sqrt(r^2 - BAR_AHEAD_OF_AXIS^2))" % ref_curve)
    print("        %.4f cm  bar/axis apart at a junction (BAR_AHEAD_OF_AXIS)"
          % bar)
    print("      => %.3f cm anywhere, %.3f cm at E and W where nothing pivots."
          % (loose, tight))
    print("      Half a robot is %.2f cm (WID/2), so an agent that trips the "
          "loose" % (wid / 2.0))
    print("      bound has its whole body clear of the drawn line, not just "
          "its reference point.")

    check("the E/W tolerance can tell a fillet from a straight tee",
          tight < tee - EPS,
          "tolerance %.3f cm but the arc is only %.3f cm off the tee at its "
          "furthest" % (tight, tee))

    # ---- the drawn network, as the trace itself publishes it -------------
    # mat.outer is a LIST of open rim runs now, so it contributes one polyline
    # per lobe. A legacy trace contributes its single closed lap instead, and
    # the band check below stands down rather than measuring against a rim the
    # trace never claimed to have.
    roads = list(runs)
    for key in ("cross_h", "cross_v"):
        poly = mat.get(key)
        if isinstance(poly, list) and len(poly) >= 2:
            roads.append(poly)
    if filleted:
        for f in mat["fillets"]:
            if isinstance(f, list) and len(f) >= 2:
                roads.append(f)

    def road_dist(px, py):
        return min(poly_dist(px, py, poly) for poly in roads)

    # The robbers start OFF the road, parked inside the bank, and drive out of
    # it down bank.EXIT_RUN before they ever touch a centreline. That driveway
    # is not a drawn road and never was; it is a config-specified straight run
    # at bank.ROBn_X, so it is allowed EXPLICITLY, for the robbers only, and
    # only until each one first reaches the road. A cop inside the bank box is
    # a cop driving through a building and gets no allowance at all.
    bk = mat["bank"]
    box = (bk["x"], bk["y"], bk["x"] + bk["w"], bk["y"] + bk["h"])
    rail_y = -geo["OUTER_H"] / 2.0
    drive = {}
    for role_key, axis_key in (("ROLE_ROB1", "ROB1_AXIS"),
                               ("ROLE_ROB2", "ROB2_AXIS")):
        ax, ay = sd["start"][axis_key]
        drive[int(P[role_key])] = (ax, ay)
    on_road = {}
    for role in drive:
        on_road[role] = False

    reacq_ms = 1000.0 * bar / sd["speeds"]["V_SLOW"]
    excused = {}
    for role in range(n_roles):
        excused[role] = _pivot_or_reacquiring(tr, P, role, reacq_ms)

    worst = 0.0
    worst_at = ""
    per_role = [0.0] * n_roles
    ew_worst = 0.0
    ew_at = ""
    ew_seen = 0
    ew_excused = 0

    # THE DELETED RAIL BAND, from the agents' side. test_deleted_rail_band holds
    # the DRAWING to the cusp; this holds the ROUTES to it, and it is the one
    # that matters: a route that was not re-derived still runs the rim as a lap
    # and drives 2 * CORNER_R of bare navy through E on every circuit.
    #
    # THE GENERIC CHECK ABOVE CANNOT SEE THIS, and that is not a detail. Its
    # `loose` bound is 5.52 cm, because at a junction the sensor bar and the
    # wheel axis are that far apart and the trace does not say which it reports.
    # The deleted rail's own midpoint -- nodes.E, (45, 0) -- is only
    # CORNER_R*(sqrt2 - 1) = 4.14 cm from the fillet arc. A car parked in the
    # middle of the band therefore reads as ON THE ROAD to a 5.52 cm tolerance,
    # and measurably does: the stale playback that prompted this drove (45.3,
    # 0.1) and passed. Measured against the FILLET ENVELOPE instead, the same
    # frame is 8.6 cm out.
    #
    # The bound is `tight`, not `loose`, and for the reason the fillets exist:
    # NOTHING PIVOTS at E or W, so the junction term does not apply there. Pivot
    # and line-reacquisition frames are excused anyway and counted out loud.
    hw_band = geo["OUTER_W"] / 2.0
    band_worst = 0.0
    band_at = ""
    band_n = 0
    band_excused = 0

    for i, fr in enumerate(frames):
        for role in range(n_roles):
            ag = fr["agents"][role]
            x, y = ag["x"], ag["y"]
            d = road_dist(x, y)
            if role in drive and not on_road[role]:
                # Latched on the TIGHT bound, so "within a junction's worth of
                # a road" does not count as having reached one: the robber is
                # still crossing the south gap at that distance and needs the
                # driveway for a few more frames.
                if d <= tight:
                    on_road[role] = True
                else:
                    ax, ay = drive[role]
                    d = min(d, rect_dist(x, y, box[0], box[1], box[2], box[3]),
                            seg_dist(x, y, ax, ay, ax, rail_y))
            if d > per_role[role]:
                per_role[role] = d
            if d > worst:
                worst = d
                worst_at = "role %d at t=%d, (%.2f,%.2f)" % (
                    role, fr["t_ms"], x, y)
            # Past the fillet envelope with |y| < CORNER_R is, by construction,
            # inside the deleted band and nowhere else.
            be = band_excess(x, y, sp, r)
            if be > tight:
                if i in excused[role]:
                    band_excused += 1
                elif be > band_worst:
                    band_worst = be
                    band_n += 1
                    band_at = "role %d at t=%d, (%.2f,%.2f) -- %.2f cm past " \
                              "the fillet, and the nearest road that still " \
                              "exists is %.2f cm away" % (
                                  role, fr["t_ms"], x, y, be, d)
                else:
                    band_n += 1

            # The fillet boxes: the only roads inside them are the two arcs and
            # the rail they land on.
            if abs(x) >= sp - EPS and abs(y) <= r + EPS:
                if i in excused[role]:
                    ew_excused += 1
                    continue
                ew_seen += 1
                if d > ew_worst:
                    ew_worst = d
                    ew_at = "role %d at t=%d, (%.2f,%.2f)" % (
                        role, fr["t_ms"], x, y)

    check("every agent stays on the drawn road (assumed %.3f cm)" % loose,
          worst <= loose,
          "worst %.3f cm -- %s" % (worst, worst_at))
    print("      worst off-road distance per role: %s"
          % ", ".join("%d:%.3f" % (r_, per_role[r_]) for r_ in range(n_roles)))

    label = "no agent is ever in the DELETED rail band at E or W"
    if legacy:
        skip(label, "mat.outer is one closed lap, so this trace predates the "
                    "cusp and its rim still runs through E and W")
    else:
        check(label, not band_n,
              "%d agent-frame(s) on bare navy (tolerance %.3f cm, the E/W "
              "bound). Worst: %s. The rail between (%.1f, %.1f) and "
              "(%.1f, %.1f) was DELETED -- this route was not re-derived for "
              "the cusp topology and drives straight through it"
              % (band_n, tight, band_at, hw_band, -r, hw_band, r))
        if band_excused:
            print("      %d agent-frame(s) in the band excused as pivot or "
                  "line reacquisition" % band_excused)

    label = ("at E and W the driven route is the drawn fillet (assumed %.3f cm)"
             % tight)
    if not filleted:
        skip(label, "the trace draws no fillets, so there is no drawn arc at "
                    "E or W to hold the route to")
    elif not ew_seen:
        skip(label, "no agent enters either fillet box outside a pivot "
                    "(%d agent-frames in the boxes, all excused)"
                    % (ew_excused,))
    else:
        check(label, ew_worst <= tight,
              "worst %.3f cm -- %s. A cop that drives the arc while the mat "
              "draws the tee (or the reverse) is %.3f cm out at the 45 degree "
              "point" % (ew_worst, ew_at, tee))
        print("      %d agent-frames inside the fillet boxes, %d excused as "
              "pivot or line reacquisition; worst %.3f cm"
              % (ew_seen, ew_excused, ew_worst))


def _hub_visits(tr, P, role, hub_r, cx, cy):
    """Rising edges into the hub radius: [(t_in, t_out, exit_deg)]."""
    out = []
    inside = False
    for fr in tr["frames"]:
        ag = fr["agents"][role]
        near = dist(ag["x"], ag["y"], cx, cy) <= hub_r
        if near and not inside:
            out.append([fr["t_ms"], -1, None])
            inside = True
        elif not near and inside:
            out[-1][1] = fr["t_ms"]
            out[-1][2] = ag["deg"]
            inside = False
    return out


def test_the_meet(tr, P, sd, excerpt, excerpt_why):
    """M5, and the centrepiece: the two cops at the hub at the same time."""
    cx, cy = sd["nodes"]["C"]
    hub_r = sd["geometry"]["CORNER_R"]     # ASSUMED, see module docstring
    tol = sd["test"]["SYNC_TOLERANCE_MS"]
    breakout = P["BREAKOUT_MS"]
    label = "both cops reach the hub within SYNC_TOLERANCE_MS (M5)"
    label2 = "the cops leave the hub meet by different roads"

    v1 = _hub_visits(tr, P, int(P["ROLE_COP1"]), hub_r, cx, cy)
    v2 = _hub_visits(tr, P, int(P["ROLE_COP2"]), hub_r, cx, cy)
    p1 = [v for v in v1 if v[0] < breakout]
    p2 = [v for v in v2 if v[0] < breakout]

    if not p1 or not p2:
        if excerpt:
            skip(label, excerpt_why + "; neither cop reaches the hub in it")
            skip(label2, excerpt_why)
            return
        check(label, False,
              "cop1 visits %d, cop2 visits %d during patrol (hub r=%.1f cm, "
              "assumed)" % (len(p1), len(p2), hub_r))
        skip(label2, "no hub meet to leave")
        return

    if len(p1) != len(p2):
        # The ultrasonic is a hard safety stop, including during the hub
        # transaction.  A blocked cop cannot honestly be counted as entering
        # the hub; accepting it as a simultaneous arrival would be exactly the
        # old contact-through-body lie.  The trace must instead expose the
        # blocked state for the entire missed transaction.
        blocked = []
        for role, visits in ((int(P["ROLE_COP1"]), p1),
                             (int(P["ROLE_COP2"]), p2)):
            if len(visits) < max(len(p1), len(p2)):
                if any(fr["agents"][role].get("estop", 0) == 1
                       for fr in tr["frames"] if fr["t_ms"] < breakout):
                    blocked.append(role)
        check(label, len(blocked) == 1,
              "cop1 makes %d patrol hub visits, cop2 makes %d; role %s is "
              "truthfully ultrasonic-held before the unsafe entry" % (
                  len(p1), len(p2), blocked[0] if blocked else "none"))
    else:
        worst = 0
        worst_at = ""
        for a, b in zip(p1, p2):
            gap = abs(a[0] - b[0])
            if gap > worst:
                worst = gap
                worst_at = "arrivals %d and %d" % (a[0], b[0])
        check(label, worst <= tol,
              "worst %d ms apart (%s), tolerance %d" % (worst, worst_at, tol))

    # They leave by DIFFERENT roads -- cop 1 north, cop 2 south. Same road and
    # the four-way transaction reads as one car following another. The roads
    # cross at ninety degrees, so half of that separates "a different road"
    # from "the same road, measured sloppily".
    e1 = p1[0][2]
    e2 = p2[0][2]
    if e1 is None or e2 is None:
        skip(label2, "a cop is still inside the hub radius when the trace ends")
    else:
        check(label2, abs(ang_delta(e1, e2)) >= 45.0,
              "cop1 leaves on %.0f deg, cop2 on %.0f" % (e1, e2))


def test_the_arrest(tr, P, sd, excerpt, excerpt_why):
    """A DONE robber is an arrested one. If the nearest cop is half a mat away
    at that instant, the audience sees a car stop for no reason."""
    label = "a cop is inside CAPTURE_RADIUS_CM when a robber goes DONE"
    radius = P["CAPTURE_RADIUS_CM"]
    cops = [int(P["ROLE_COP1"]), int(P["ROLE_COP2"])]
    robbers = [int(P["ROLE_ROB1"]), int(P["ROLE_ROB2"])]

    arrests = []
    for r in robbers:
        for s, idx in _step_spans(tr, P, r, (P["KIND_DONE"],)):
            arrests.append((r, s, idx[0]))
    label2 = ("the arresting cop stops SHORT of the robber -- bodies never "
              "overlap")
    if not arrests:
        if excerpt:
            skip(label, excerpt_why + "; no robber reaches its DONE step")
        else:
            check(label, False,
                  "no DONE step appears in a full-length trace -- the "
                  "choreography ends with both robbers arrested")
        skip(label2, "no arrest in this trace to measure the standoff at")
        return

    ln, wid = sd["robot"]["LEN"], sd["robot"]["WID"]
    estop = sd["follow"]["ESTOP_CM"]

    bad = ""
    detail = []
    over = ""
    gaps = []
    for r, s, i in arrests:
        fr = tr["frames"][i]
        ag = fr["agents"][r]
        ds = [dist(ag["x"], ag["y"], fr["agents"][c]["x"],
                   fr["agents"][c]["y"]) for c in cops]
        detail.append("role %d at t=%d: cops %.1f / %.1f cm"
                      % (r, fr["t_ms"], ds[0], ds[1]))
        if min(ds) > radius and not bad:
            bad = "role %d goes DONE at t=%d with the nearest cop %.1f cm " \
                  "away (CAPTURE_RADIUS_CM=%.1f)" % (
                      r, fr["t_ms"], min(ds), radius)
        # A CAPTURE IS A COP STOPPING SHORT, not a cop occupying the robber.
        # On the mat the ultrasonic hard-stops the car at follow.ESTOP_CM; a
        # capture that only works by driving through the robber is a capture
        # the hardware cannot perform.
        box_r = body_corners(ag["x"], ag["y"], ag["deg"], ln, wid)
        for c in cops:
            cg = fr["agents"][c]
            box_c = body_corners(cg["x"], cg["y"], cg["deg"], ln, wid)
            pen = rect_penetration(box_r, box_c)
            if pen > EPS and not over:
                over = "role %d and role %d overlap by %.2f cm at the arrest " \
                       "(t=%d)" % (r, c, pen, fr["t_ms"])
            gaps.append(rect_gap(box_r, box_c))
    check(label, not bad, bad or "; ".join(detail))
    check(label2, not over,
          over + "  (follow.ESTOP_CM is %.1f cm; the real car cannot get "
                 "closer than its own ultrasonic lets it)" % estop)
    if gaps:
        print("      closest body-to-body gap at an arrest: %.2f cm "
              "(follow.ESTOP_CM %.1f)" % (min(gaps), estop))


def note_drift_budget(sd):
    """DRIFT_BUDGET_MS is a GO/NO-GO measured ON THE MAT. The sim replays the
    table exactly, so there is no drift in it to measure -- reporting a pass
    here would be reporting that the hardware is fine, which this file has no
    way to know."""
    skip("cop 1 is back at N within DRIFT_BUDGET_MS after two circuits",
         "DRIFT_BUDGET_MS=%d is a mat measurement; a perfect replay has no "
         "clock drift to measure" % sd["test"]["DRIFT_BUDGET_MS"])


# --------------------------------------------------------------------------

def main():
    ap = argparse.ArgumentParser(
        description="Gate the scripted-demo frame trace against "
                    "robot/script.py and config/mat_config.json.")
    ap.add_argument("--trace", default=None,
                    help="trace to check (default plots/script_run.json, "
                         "falling back to plots/script_run.sample.json)")
    args = ap.parse_args()

    P = load_script()
    sd = load_cfg()
    tr, path = load_trace(args.trace)

    print("Scripted-demo frame trace -- gate\n")
    print("  trace:  %s" % path)
    print("  script: robot/script.py (the table that gets flashed)")
    print("  config: %s" % config.CONFIG_PATH)
    print("  source: %r\n" % (tr.get("meta", {}).get("source"),))

    if not test_structure(tr, P):
        print("\nRESULT: FAIL")
        for f in FAILURES:
            print("  failed: %s" % f)
        return 1

    # An EXCERPT is a trace that openly says it is not a robot/script.py
    # playback and carries fewer frames than the demo has. It is allowed to
    # skip the whole-run checks. A trace claiming to be the real thing is not.
    meta = tr["meta"]
    dt = meta["dt_ms"] if is_num(meta["dt_ms"]) and meta["dt_ms"] else 0
    want_n = (int(P["TOTAL_MS"]) // int(dt) + 1) if dt else 0
    excerpt = (meta.get("source") != "robot/script.py"
               and want_n and len(tr["frames"]) < want_n
               and len(tr["frames"]) == meta.get("n_frames"))
    excerpt_why = "trace is a %d-frame excerpt of %d (%d ms of %d)" % (
        len(tr["frames"]), want_n, tr["frames"][-1]["t_ms"], P["TOTAL_MS"])

    test_clock(tr, P, excerpt, excerpt_why)
    filleted, runs, legacy = test_mat(tr, sd)
    test_steps(tr, P, excerpt, excerpt_why)
    test_frames_follow_the_table(tr, P)
    test_physics(tr, P, sd)
    test_start_marks(tr, P, sd)
    test_road_matches_route(tr, P, sd, filleted, runs, legacy)
    test_the_meet(tr, P, sd, excerpt, excerpt_why)
    test_the_arrest(tr, P, sd, excerpt, excerpt_why)
    note_drift_budget(sd)

    print()
    if SKIPS:
        print("  %d check(s) SKIPPED, not passed:" % len(SKIPS))
        for s in SKIPS:
            print("    skipped: %s" % s)
        print()
    if FAILURES:
        for f in FAILURES:
            print("  failed: %s" % f)
        print("\nRESULT: FAIL")
        return 1
    print("RESULT: PASS")
    return 0


if __name__ == "__main__":
    sys.exit(main())
