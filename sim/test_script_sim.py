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
was taped. Two thresholds below are ASSUMED and say so in their own messages:
the hub radius (taken as geometry.CORNER_R) and the pivot position tolerance
(taken as twice robot.BAR_AHEAD_OF_AXIS, because the trace does not say whether
x,y is the sensor bar or the wheel axis and a pivot about one moves the other).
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


def is_num(v):
    return isinstance(v, (int, float)) and not isinstance(v, bool)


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
    print("\nThe mat")

    mat = tr["mat"]
    geo = sd["geometry"]
    nodes = sd["nodes"]

    missing = [k for k in ("outer", "cross_h", "cross_v", "nodes", "bank",
                           "signs") if k not in mat]
    if not check("mat carries outer/cross_h/cross_v/nodes/bank/signs",
                 not missing, "missing " + str(missing)):
        return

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

    outer = mat["outer"]
    closed = len(outer) > 4 and abs(outer[0][0] - outer[-1][0]) <= EPS \
        and abs(outer[0][1] - outer[-1][1]) <= EPS
    check("the outer rim is a closed polyline", closed,
          "%d points, ends %r / %r" % (len(outer), outer[0], outer[-1]))

    hw = geo["OUTER_W"] / 2.0
    hh = geo["OUTER_H"] / 2.0
    max_x = max(abs(p[0]) for p in outer)
    max_y = max(abs(p[1]) for p in outer)
    check("the rim spans OUTER_W x OUTER_H and no further",
          abs(max_x - hw) <= EPS and abs(max_y - hh) <= EPS,
          "extent %.3f x %.3f, config %.3f x %.3f" % (max_x, max_y, hw, hh))

    for key, ends in (("cross_h", ("W", "E")), ("cross_v", ("S", "N"))):
        poly = mat[key]
        a = (poly[0][0], poly[0][1])
        b = (poly[-1][0], poly[-1][1])
        want = [tuple(nodes[ends[0]]), tuple(nodes[ends[1]])]
        got_ok = (min(dist(a[0], a[1], want[0][0], want[0][1]),
                      dist(a[0], a[1], want[1][0], want[1][1])) <= EPS
                  and min(dist(b[0], b[1], want[0][0], want[0][1]),
                          dist(b[0], b[1], want[1][0], want[1][1])) <= EPS
                  and dist(a[0], a[1], b[0], b[1]) > EPS)
        through_hub = poly_dist(nodes["C"][0], nodes["C"][1], poly) <= EPS
        check("%s runs %s..%s through the hub" % (key, ends[0], ends[1]),
              got_ok and through_hub,
              "ends %r %r, hub distance %.4f" % (
                  a, b, poly_dist(nodes["C"][0], nodes["C"][1], poly)))

    test_signs(mat, sd)
    test_bank(mat, sd)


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
    for r, s, idx in spans:
        # Total swept, accumulated frame to frame so a swing past 180 still
        # adds up instead of wrapping.
        swept = 0.0
        for j in range(len(idx) - 1):
            swept += ang_delta(frames[idx[j + 1]]["agents"][r]["deg"],
                               frames[idx[j]]["agents"][r]["deg"])
        if abs(swept) <= EPS:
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

    check("every PIVOT sweeps the heading, the commanded way",
          not flat and not bad,
          (("headings snap at " + ", ".join(flat[:3])) if flat else bad)
          + ("  (%d pivots checked)" % len(spans)))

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
        check(label, False, "cop1 makes %d patrol hub visits, cop2 makes %d"
              % (len(p1), len(p2)))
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
    if not arrests:
        if excerpt:
            skip(label, excerpt_why + "; no robber reaches its DONE step")
        else:
            check(label, False,
                  "no DONE step appears in a full-length trace -- the "
                  "choreography ends with both robbers arrested")
        return

    bad = ""
    detail = []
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
    check(label, not bad, bad or "; ".join(detail))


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
    test_mat(tr, sd)
    test_steps(tr, P, excerpt, excerpt_why)
    test_frames_follow_the_table(tr, P)
    test_physics(tr, P, sd)
    test_start_marks(tr, P, sd)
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
