"""Turn a scripted-demo frame trace into one self-contained, scrubbable web page.

    python3 -m sim.script_player                      -> plots/script_player.html
    python3 sim/script_player.py --trace path.json
    python3 -m sim.script_player --out /tmp/page.html

WHAT THIS IS
------------
`sim/script_sim.py` plays robot/script.py's hardcoded 71 s choreography and writes
ONE file, `plots/script_run.json`, described by `docs/script_trace_schema.md`. This
reads that file and nothing else, and inlines it into `sim/script_player_template.html`.

It contains NO policy, NO physics and NO geometry of its own. Every road, node, sign
and robot pose on the page came out of the trace. If the page and the robot disagree
about where a road is, the trace is wrong -- there is nowhere else for the drawing to
have come from. That is the entire reason the schema is a contract.

THE MAT IS TWO LOBES, NOT A LAP
-------------------------------
`docs/mat_topology_v2.md`, confirmed against a photograph of the printed mat on
2026-07-30: the rail between the two fillet tangent points at each end is DELETED.
Both arcs meet the spine at a single cusp at (+/-SPOKE_EC_STRAIGHT, 0), nothing exists
between (+/-OUTER_W/2, -CORNER_R) and (+/-OUTER_W/2, +CORNER_R), and the rim is
therefore an UPPER run and a LOWER run -- two rounded lobes sharing the spine. A car
coming down the right rail must curve into the spine; it cannot continue through E.

So `mat.outer` is a LIST of open polylines. A trace written before that carries one
flat closed polyline instead; it still draws, exactly as it describes itself, under a
banner saying it predates the cusp. What must never happen is drawing that lap
silently, as if it were the mat.

THE ONE NUMBER THAT IS NOT IN THE TRACE
---------------------------------------
The robot's own footprint, because the schema does not carry it and a robot drawn at
an invented size is a robot whose clearances are a lie. It is read from
`config/mat_config.json` -> `scripted_demo.robot` (LEN/WID = 11.0 x 10.0 cm, MEASURED
2026-07-30), which is the same section gen_script.py builds the timeline from. Every
car on the page is drawn as that rectangle, oriented by its own `deg`, so the gap
between two of them is a gap you can see and measure rather than take on trust -- and
two bodies that occupy the same square inch are reported in a banner instead of being
quietly stacked. Colours come from `render` for consistency with the other player;
colours are presentation, not measurements, and the template has its own fallbacks.

RUNNABLE BEFORE THE SIM EXISTS
------------------------------
If `--trace` is absent the exporter falls back to `plots/script_run.sample.json` -- the
4-frame synthetic instance of the same contract -- says so loudly on stdout, and the
page carries a banner saying so too. A page built from the sample must never be
mistaken for a page built from a run.

SELF-CONTAINED
--------------
No CDN, no external stylesheet, font, image or fetch. The JSON is inlined at two
comment tokens the template carries, which keeps the template valid, runnable
JavaScript on its own, and keeps the trace in the page byte-for-byte as the contract
describes it. The page opens from file:// with the network off.
"""

import argparse
import json
import math
import os
import sys

if __package__ in (None, ""):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PLOT_DIR = os.path.join(ROOT, "plots")
CONFIG_PATH = os.path.join(ROOT, "config", "mat_config.json")
TEMPLATE = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                        "script_player_template.html")

DEFAULT_TRACE = os.path.join(PLOT_DIR, "script_run.json")
SAMPLE_TRACE = os.path.join(PLOT_DIR, "script_run.sample.json")
DEFAULT_OUT = os.path.join(PLOT_DIR, "script_player.html")

#: The two tokens the template hands over to this file. Comments rather than bare
#: names so the template stays valid JavaScript that can be opened on its own.
TRACE_TOKEN = "/*__SCRIPT_TRACE__*/null"
META_TOKEN = "/*__SCRIPT_META__*/null"

KIND_NAMES = ["HOLD", "FOLLOW", "PIVOT", "CREEP", "DONE"]
KIND_PIVOT = 2

#: How far two things may sit apart, in cm, and still be called the same point.
#: The trace rounds its polylines to 4 dp, so this is loose enough for rounding
#: and 5x tighter than the drawn tape, which is what a seam would have to be
#: bigger than to be visible at all.
JOIN_TOL_CM = 0.05


# --------------------------------------------------------------------------------------
# LOADING
# --------------------------------------------------------------------------------------

def resolve_trace(path):
    """(path, is_sample). Falls back to the synthetic sample, loudly."""
    if os.path.exists(path):
        return path, False
    print("  NOTICE: %s does not exist yet." % _rel(path))
    if not os.path.exists(SAMPLE_TRACE):
        print("  ERROR: and neither does the fallback %s" % _rel(SAMPLE_TRACE))
        return None, False
    print("  NOTICE: falling back to %s -- 4 SYNTHETIC frames, obviously fake"
          % _rel(SAMPLE_TRACE))
    print("  NOTICE: numbers. The page will say so. Nothing built from it is a")
    print("  NOTICE: measurement or a rehearsal of anything.")
    return SAMPLE_TRACE, True


def _rel(path):
    try:
        return os.path.relpath(path, ROOT)
    except ValueError:
        return path


def load_config():
    """The robot footprint and the mat palette. Nothing else is read from config.

    Read straight out of the JSON rather than through sim/config.py, the same way
    sim/gen_script.py does: sim/config.py models the ADAPTIVE mat in inches, and this
    page draws the scripted mat in cm. Two mats, two unit systems, one loader each.
    """
    with open(CONFIG_PATH) as fh:
        cfg = json.load(fh)
    rb = cfg["scripted_demo"]["robot"]
    rn = cfg.get("render", {})
    return {
        "robot": {
            "len_cm": float(rb["LEN"]),
            "wid_cm": float(rb["WID"]),
            # Drawn as the body, but the bracket is what actually hits things, so the
            # page says both rather than quietly picking the flattering one.
            "len_with_bracket_cm": float(rb.get("LEN_WITH_BRACKET", rb["LEN"])),
            "source": "config/mat_config.json -> scripted_demo.robot (MEASURED)",
        },
        "colours": {
            "field": rn.get("FIELD_COLOR"),
            "line": rn.get("LINE_COLOR"),
            "gold": rn.get("BUILDING_COLOR"),
            "cop": rn.get("COP_COLOR"),
            "robber": rn.get("ROBBER_COLOR"),
            "corpse": rn.get("CORPSE_COLOR"),
            "stop": rn.get("STOP_SIGN_COLOR"),
        },
    }


# --------------------------------------------------------------------------------------
# CONTRACT CHECK
# --------------------------------------------------------------------------------------

def _dist(p, q):
    return ((p[0] - q[0]) ** 2 + (p[1] - q[1]) ** 2) ** 0.5


def _dist_to_polyline(p, pts):
    """Shortest distance from a point to a polyline, cm. Segment-wise, so a
    tangent point landing part-way along the rail's straight still counts as
    touching it."""
    best = float("inf")
    for i in range(len(pts) - 1):
        ax, ay = pts[i]
        bx, by = pts[i + 1]
        dx, dy = bx - ax, by - ay
        den = dx * dx + dy * dy
        if den <= 0.0:
            t = 0.0
        else:
            t = ((p[0] - ax) * dx + (p[1] - ay) * dy) / den
            t = max(0.0, min(1.0, t))
        best = min(best, _dist(p, [ax + t * dx, ay + t * dy]))
    return best


def outer_runs(mat):
    """(runs, legacy) -- `mat.outer` normalised to a LIST of polylines.

    The cusp topology makes the rim two OPEN runs, one per lobe. A trace written
    before it carries one flat CLOSED polyline. Both are handed back the same
    way -- as a list -- so nothing downstream has to branch on the shape to draw
    it, and `legacy` says which arrived so the page can say so out loud.
    """
    outer = mat.get("outer")
    if not isinstance(outer, list) or not outer:
        return [], False
    head = outer[0]
    if isinstance(head, list) and head and isinstance(head[0], list):
        return [p for p in outer
                if isinstance(p, list) and len(p) >= 2], False
    return [outer], True


def _dist_to_runs(p, runs):
    best = float("inf")
    for poly in runs:
        best = min(best, _dist_to_polyline(p, poly))
    return best


def check_outer(mat, warn):
    """The rim is TWO OPEN RUNS, not a lap -- docs/mat_topology_v2.md.

    A trace still carrying one closed polyline draws, because a player that
    refuses to open is no use for finding out why a trace is odd. It draws the
    lap the trace describes, and it says, at the top of the page, that the lap
    is not on the mat any more.
    """
    runs, legacy = outer_runs(mat)
    if not runs:
        warn.append("mat.outer holds no usable polyline; the rim will not be "
                    "drawn at all")
        return runs, legacy
    if legacy:
        warn.append(
            "mat.outer is ONE CLOSED POLYLINE. This trace PREDATES the cusp "
            "topology in docs/mat_topology_v2.md: the rail between the two "
            "fillet tangent points at each end has been DELETED and the rim is "
            "two open lobes sharing the spine, not a lap. The rim below is "
            "drawn exactly as the trace states it, so E and W will read as a "
            "continuous rail across bare navy and the page will show a lap no "
            "car can drive. Regenerate the trace.")
        return runs, legacy
    if len(runs) != 2:
        warn.append("mat.outer holds %d rim run(s); the cusp topology has two, "
                    "an upper lobe and a lower one" % len(runs))
    for i, run in enumerate(runs):
        if _dist(run[0], run[-1]) <= JOIN_TOL_CM:
            warn.append("mat.outer[%d] closes on itself; a lobe's rim run is "
                        "OPEN -- it stops at a fillet tangent point" % i)
    return runs, legacy


def check_fillets(mat, warn, runs, legacy):
    """The E/W ends of the cross road are a CUSP -- see docs/mat_topology_v2.md.

    `cross_h` is the straight SPINE only and stops short of the rail; two
    quarter arcs per end carry it round into the rail tangentially, and both of
    them start on the SAME point, the cusp. All of this is a warning rather than
    a fatal: a trace written before the contract changed still draws, it just
    draws a T. What must never happen is drawing that T silently, as if it were
    the mat.
    """
    if "fillets" not in mat:
        warn.append("mat has no 'fillets' -- this trace PREDATES the filleted E/W "
                    "contract in docs/script_trace_schema.md. The cross road is drawn "
                    "exactly as the trace states it, so E and W will read as square "
                    "tees where the mat has curves. Regenerate the trace.")
        return
    fil = mat["fillets"]
    if not isinstance(fil, list) or len(fil) != 4:
        warn.append("mat.fillets has %s entries; the contract says EXACTLY 4, in the "
                    "order NE, SE, NW, SW"
                    % (len(fil) if isinstance(fil, list) else "non-list"))
        return
    for i, arc in enumerate(fil):
        if not isinstance(arc, list) or len(arc) < 2:
            warn.append("mat.fillets[%d] is not a polyline of 2 or more points; it "
                        "cannot be drawn" % i)
            return

    # A seam is the one thing the eye reads instantly, and the CUSP is the
    # sharpest join on the mat -- spine, upper arc and lower arc all landing on
    # one point. Check both ends of every arc: one endpoint on a spine end, the
    # other on a rim run.
    spine = mat.get("cross_h") or []
    ends = [spine[0], spine[-1]] if len(spine) >= 2 else []
    for i, arc in enumerate(fil):
        if ends:
            near = min(min(_dist(arc[0], e), _dist(arc[-1], e)) for e in ends)
            if near > JOIN_TOL_CM:
                warn.append("mat.fillets[%d] starts %.2f cm from the nearer end of "
                            "mat.cross_h; that gap will be drawn at the cusp, which "
                            "is where the eye is" % (i, near))
        if runs:
            far = min(_dist_to_runs(arc[0], runs), _dist_to_runs(arc[-1], runs))
            if far > JOIN_TOL_CM:
                warn.append("mat.fillets[%d] misses every rim run by %.2f cm; the "
                            "contract has it meeting the rail tangentially" % (i, far))

    # Both arcs at an end land on ONE point. A pair that ends a millimetre apart
    # is not a cusp, it is a stub of rail, and it will show.
    if not legacy:
        for a, b, side in ((0, 1, "east"), (2, 3, "west")):
            gap = _dist(fil[a][0], fil[b][0])
            if gap > JOIN_TOL_CM:
                warn.append("the two %s fillets start %.2f cm apart (%r and %r); "
                            "both arcs meet the spine on ONE cusp"
                            % (side, gap, fil[a][0], fil[b][0]))

    # And the spine itself must have let go of the rail. If it still reaches the
    # nominal E/W centres the page draws a Y over a T and the stub shows.
    nodes = mat.get("nodes") or {}
    for name in ("E", "W"):
        n = nodes.get(name)
        if not n or not ends:
            continue
        if min(_dist(e, n) for e in ends) <= JOIN_TOL_CM:
            warn.append("mat.cross_h still reaches nodes.%s -- with fillets present that "
                        "leaves a straight stub crossing them to the rail. The spine "
                        "stops at +/-SPOKE_EC_STRAIGHT." % name)


#: How finely a straight road segment is sampled when it is tested against the
#: deleted rail band. Drawing resolution, not a physical tolerance: the rim this
#: replaced ran (45, 20.5) straight to (45, -20.5) with NO vertex anywhere in
#: between, so a test that only looked at published points would have seen an
#: empty band and a rail straight through it.
BAND_SAMPLE_CM = 0.5


def check_band(mat, warn, runs, legacy):
    """Nothing may be DRAWN between the two fillet tangent points at either end.

    Everything here comes out of the trace: the cusp is where the arcs start,
    the tangent point is where they end, and below the tangent point the only
    road at that end of the mat is the arc itself -- so the arc's own circle is
    the boundary. A point past it, with |y| under the tangent height, is in the
    band. No tape width has to be invented for that to be exact, and a flattened
    arc's chords lie inside their circle, so the arcs pass their own test.
    """
    if legacy or not runs:
        return
    fil = mat.get("fillets")
    if not isinstance(fil, list) or len(fil) != 4:
        return
    for arc in fil:
        if not isinstance(arc, list) or len(arc) < 2:
            return

    roads = [("outer[%d]" % i, p) for i, p in enumerate(runs)]
    for key in ("cross_h", "cross_v"):
        poly = mat.get(key)
        if isinstance(poly, list) and len(poly) >= 2:
            roads.append((key, poly))
    for i, arc in enumerate(fil):
        roads.append(("fillets[%d]" % i, arc))

    for a, side, sgn in ((0, "east", 1.0), (2, "west", -1.0)):
        sp = abs(fil[a][0][0])
        r = abs(fil[a][-1][1])
        hw = abs(fil[a][-1][0])
        if r <= 0 or hw <= sp:
            continue
        worst = 0.0
        worst_at = ""
        for name, poly in roads:
            for i in range(len(poly) - 1):
                p, q = poly[i], poly[i + 1]
                n = max(2, int(_dist(p, q) / BAND_SAMPLE_CM) + 2)
                for j in range(n):
                    u = j / float(n - 1)
                    x = p[0] + u * (q[0] - p[0])
                    y = p[1] + u * (q[1] - p[1])
                    if abs(y) >= r or x * sgn <= 0.0:
                        continue
                    lim = sp + math.sqrt(max(r * r - (r - abs(y)) ** 2, 0.0))
                    e = abs(x) - lim
                    if e > worst + JOIN_TOL_CM:
                        worst = e
                        worst_at = "%s, (%.2f, %.2f)" % (name, x, y)
        if worst > JOIN_TOL_CM:
            warn.append(
                "a road is drawn INSIDE the deleted rail band at the %s cusp: "
                "%s is %.2f cm past the fillet, and the rail between "
                "(%.1f, %.1f) and (%.1f, %.1f) does not exist on the printed "
                "mat (docs/mat_topology_v2.md). It will be drawn over bare navy."
                % (side, worst_at, worst, hw, -r, hw, r))


def check(tr):
    """(fatal, warn) against docs/script_trace_schema.md.

    Fatal is reserved for what makes the DRAWING wrong or impossible -- a missing mat,
    an agent list that does not line up with the roles, a clock that was accumulated
    instead of computed. Everything else is a warning, because a player that refuses
    to open is no use for finding out why a trace is odd.
    """
    fatal = []
    warn = []

    for key in ("meta", "mat", "roles", "steps", "frames"):
        if key not in tr:
            fatal.append("missing top-level key %r" % key)
    if fatal:
        return fatal, warn

    meta, mat = tr["meta"], tr["mat"]
    for key in ("total_ms", "dt_ms", "n_frames", "provisional"):
        if key not in meta:
            warn.append("meta is missing %r" % key)
    for key in ("outer", "cross_h", "cross_v", "nodes", "bank", "signs"):
        if key not in mat:
            fatal.append("mat is missing %r -- nothing to draw" % key)
    if fatal:
        return fatal, warn

    runs, legacy = check_outer(mat, warn)
    check_fillets(mat, warn, runs, legacy)
    check_band(mat, warn, runs, legacy)

    for name in ("C", "N", "S", "E", "W"):
        if name not in mat["nodes"]:
            warn.append("mat.nodes has no %r" % name)
    for key in ("x", "y", "w", "h"):
        if key not in mat["bank"]:
            fatal.append("mat.bank has no %r" % key)

    roles = tr["roles"]
    if not isinstance(roles, list) or not roles:
        fatal.append("roles must be a non-empty list")
        return fatal, warn
    if len(roles) != 4:
        warn.append("roles has %d entries; the contract says 4" % len(roles))

    # 4 signs, none at the hub. The repo's SIGN_APPROACHES puts two at the hub and the
    # adaptive renderer draws them there; that clutter is what this page replaces, so
    # a trace that reintroduces it gets said out loud rather than drawn quietly.
    signs = mat["signs"]
    if len(signs) != 4:
        warn.append("mat.signs has %d entries; the contract says EXACTLY 4" % len(signs))
    reds = len([s for s in signs if s.get("colour") == "red"])
    greens = len([s for s in signs if s.get("colour") == "green"])
    if reds != 2 or greens != 2:
        warn.append("mat.signs is %d red / %d green; the contract says 2 and 2"
                    % (reds, greens))
    for s in signs:
        if "facing_deg" not in s:
            warn.append("a sign has no facing_deg -- it will be drawn facing east")
        hub = mat["nodes"].get("C", [0.0, 0.0])
        if abs(s.get("x", 0) - hub[0]) < 1e-6 and abs(s.get("y", 0) - hub[1]) < 1e-6:
            warn.append("a sign sits ON the hub; the contract puts all four at outer corners")

    frames = tr["frames"]
    if not frames:
        fatal.append("frames is empty")
        return fatal, warn
    dt = meta.get("dt_ms", 0)
    for i, f in enumerate(frames):
        if "t_ms" not in f or "agents" not in f:
            fatal.append("frame %d has no t_ms/agents" % i)
            break
        if len(f["agents"]) != len(roles):
            fatal.append("frame %d has %d agents, roles has %d"
                         % (i, len(f["agents"]), len(roles)))
            break
        # t_ms is COMPUTED, never accumulated -- the schema calls this non-negotiable and
        # every timing claim on the page rests on it. An off-by-a-tick clock here means
        # the page's seconds are not the robot's seconds.
        if dt and f["t_ms"] != i * dt:
            fatal.append("frame %d has t_ms=%s; frame_index * dt_ms is %d. The clock was "
                         "accumulated, not computed." % (i, f["t_ms"], i * dt))
            break
    if fatal:
        return fatal, warn

    if meta.get("n_frames") not in (None, len(frames)):
        warn.append("meta.n_frames is %s but there are %d frames"
                    % (meta.get("n_frames"), len(frames)))

    have = set()
    for s in tr["steps"]:
        have.add((s.get("role"), s.get("index")))
    missing = 0
    for f in frames:
        for r, a in enumerate(f["agents"]):
            i = a.get("step", -1)
            if i is not None and i >= 0 and (r, i) not in have:
                missing += 1
    if missing:
        warn.append("%d frame/agent step references have no entry in steps[]; those "
                    "readouts will show a dash" % missing)
    return fatal, warn


# --------------------------------------------------------------------------------------
# BODIES -- four cars with footprints, not four points
# --------------------------------------------------------------------------------------

def _body_corners(x, y, deg, ln, wid):
    """The four corners of a car, world cm. The rectangle is CENTRED on the
    reported (x,y) -- the same rectangle the page draws -- so what is measured
    here is exactly what a viewer sees."""
    a = math.radians(deg)
    ux, uy = math.cos(a), math.sin(a)
    px, py = -uy, ux
    hl, hw = ln / 2.0, wid / 2.0
    out = []
    for sx, sy in ((1.0, 1.0), (1.0, -1.0), (-1.0, -1.0), (-1.0, 1.0)):
        out.append((x + sx * hl * ux + sy * hw * px,
                    y + sx * hl * uy + sy * hw * py))
    return out


def _penetration(a, b):
    """Overlap depth of two convex polygons, cm; 0 when clear. Separating-axis
    theorem, i.e. ORIENTED rectangles -- a bounding circle would call two cars
    at ninety degrees at a junction a collision when they are 12 cm apart."""
    best = float("inf")
    for poly in (a, b):
        n = len(poly)
        for i in range(n):
            ax, ay = poly[i]
            bx, by = poly[(i + 1) % n]
            nx, ny = -(by - ay), (bx - ax)
            ln = (nx * nx + ny * ny) ** 0.5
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


def body_overlaps(tr, robot):
    """Where two cars occupy the same space, measured on the MEASURED footprint.

    This page draws every car at robot.LEN x robot.WID, so two of them
    interpenetrating is a thing a viewer can see -- and did see, before anything
    measured it. Rather than stack them quietly, the page says so at the top and
    names the worst instant.
    """
    ln, wid = robot["len_cm"], robot["wid_cm"]
    roles = tr["roles"]
    worst = 0.0
    worst_at = None
    frames_hit = 0
    for fr in tr["frames"]:
        boxes = [_body_corners(a["x"], a["y"], a["deg"], ln, wid)
                 for a in fr["agents"]]
        hit = False
        for i in range(len(boxes)):
            for j in range(i + 1, len(boxes)):
                pen = _penetration(boxes[i], boxes[j])
                if pen <= 1e-9:
                    continue
                hit = True
                if pen > worst:
                    worst = pen
                    worst_at = {"t_ms": fr["t_ms"], "a": roles[i],
                                "b": roles[j], "cm": round(pen, 3)}
        if hit:
            frames_hit += 1
    return {"frames": frames_hit, "worst_cm": round(worst, 3),
            "worst_at": worst_at, "len_cm": ln, "wid_cm": wid}


# --------------------------------------------------------------------------------------
# SUMMARY -- everything here is DERIVED FROM THE TRACE, and labelled as such
# --------------------------------------------------------------------------------------

def summarise(tr):
    """Headline numbers the page shows. All of them are sums over the trace's own
    tables -- nothing is looked up, assumed, or carried over from a measurement."""
    frames = tr["frames"]
    steps = tr["steps"]
    roles = tr["roles"]

    per_role = []
    for r in range(len(roles)):
        mine = [s for s in steps if s.get("role") == r]
        pivot_ms = sum(s.get("ms", 0) for s in mine if s.get("kind") == KIND_PIVOT)
        still_ms = sum(s.get("ms", 0) for s in mine
                       if s.get("kind") in (0, KIND_PIVOT, 4))
        per_role.append({
            "role": roles[r],
            "steps": len(mine),
            "pivots": len([s for s in mine if s.get("kind") == KIND_PIVOT]),
            "pivot_ms": pivot_ms,
            "still_ms": still_ms,
            "total_ms": sum(s.get("ms", 0) for s in mine),
        })

    return {
        "frames": len(frames),
        "span_ms": frames[-1]["t_ms"] - frames[0]["t_ms"],
        "first_ms": frames[0]["t_ms"],
        "last_ms": frames[-1]["t_ms"],
        "steps": len(steps),
        "pivots": sum(p["pivots"] for p in per_role),
        "pivot_ms": sum(p["pivot_ms"] for p in per_role),
        "per_role": per_role,
    }


# --------------------------------------------------------------------------------------
# MAIN
# --------------------------------------------------------------------------------------

def build_page(trace_blob, meta_blob):
    with open(TEMPLATE) as fh:
        page = fh.read()
    for token in (TRACE_TOKEN, META_TOKEN):
        if page.count(token) != 1:
            raise ValueError("%s must contain exactly one %s (found %d)"
                             % (_rel(TEMPLATE), token, page.count(token)))
    # Only a closing script tag can break out of the block; JSON carries no other
    # HTML-significant text, so this is the whole escape.
    page = page.replace(TRACE_TOKEN, trace_blob.replace("</", "<\\/"))
    page = page.replace(META_TOKEN, meta_blob.replace("</", "<\\/"))
    return page


def main(argv=None):
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--trace", default=DEFAULT_TRACE,
                    help="frame trace to render (default plots/script_run.json; "
                         "falls back to plots/script_run.sample.json)")
    ap.add_argument("--out", default=DEFAULT_OUT, help="page to write")
    ap.add_argument("--strict", action="store_true",
                    help="treat contract warnings as errors")
    args = ap.parse_args(argv)

    print("Pursuit City -- scripted-demo player")
    path, is_sample = resolve_trace(args.trace)
    if path is None:
        return 1
    with open(path) as fh:
        tr = json.load(fh)
    print("  trace   %s" % _rel(path))

    fatal, warn = check(tr)
    for w in warn:
        print("  WARN    %s" % w)
    for f in fatal:
        print("  FAIL    %s" % f)
    if fatal:
        print("  the trace does not satisfy docs/script_trace_schema.md; nothing written")
        return 1
    if warn and args.strict:
        print("  --strict: %d warning(s) treated as errors; nothing written" % len(warn))
        return 1

    meta = tr["meta"]
    summary = summarise(tr)
    cfg = load_config()

    runs, legacy = outer_runs(tr["mat"])
    bodies = body_overlaps(tr, cfg["robot"])

    page_meta = {
        "trace_path": _rel(path),
        "is_sample": is_sample,
        "requested_path": _rel(args.trace),
        "warnings": warn,
        "summary": summary,
        "bodies": bodies,
        "legacy_rim": legacy,
        "robot": cfg["robot"],
        "colours": cfg["colours"],
        "kind_names": KIND_NAMES,
        "generator": "sim/script_player.py",
    }

    print("  meta    total %.1f s, dt %d ms, %s frames declared, source %r"
          % (meta.get("total_ms", 0) / 1000.0, meta.get("dt_ms", 0),
             meta.get("n_frames"), meta.get("source")))
    print("  frames  %d, spanning %.2f s -> %.2f s"
          % (summary["frames"], summary["first_ms"] / 1000.0, summary["last_ms"] / 1000.0))
    print("  steps   %d over %d roles; %d pivots, %.1f s of pivoting summed over all cars"
          % (summary["steps"], len(tr["roles"]), summary["pivots"],
             summary["pivot_ms"] / 1000.0))
    fil = tr["mat"].get("fillets")
    if fil:
        print("  roads   spine %.1f cm wide across the hub, %d fillet arcs -- E and W "
              "drawn as the cusps they are" % (abs(tr["mat"]["cross_h"][-1][0]
                                                   - tr["mat"]["cross_h"][0][0]),
                                               len(fil)))
    else:
        print("  roads   NO mat.fillets: pre-fillet trace, E and W will draw as square "
              "tees. The page says so in a banner.")
    if legacy:
        print("  rim     ONE CLOSED LAP of %d points -- this trace PREDATES the cusp "
              "topology" % len(runs[0]))
        print("          (docs/mat_topology_v2.md). It is drawn as the trace states it, "
              "with a")
        print("          banner saying the lap is not on the printed mat any more.")
    else:
        print("  rim     %d open run(s), %s points -- two lobes sharing the spine, "
              "meeting at a" % (len(runs), "/".join(str(len(p)) for p in runs)))
        print("          cusp at each end. The rim is NOT a lap and E/W are not "
              "junctions.")
    if bodies["worst_at"]:
        print("  BODIES  %d frame(s) have two cars overlapping, worst %.2f cm "
              "(%s and %s at t=%d)"
              % (bodies["frames"], bodies["worst_cm"], bodies["worst_at"]["a"],
                 bodies["worst_at"]["b"], bodies["worst_at"]["t_ms"]))
        print("          Drawn at the measured %.1f x %.1f cm footprint, so this is "
              "visible on the page." % (bodies["len_cm"], bodies["wid_cm"]))
    else:
        print("  bodies  no two cars overlap in any frame, at the measured "
              "%.1f x %.1f cm footprint" % (bodies["len_cm"], bodies["wid_cm"]))
    print("  signs   %d (%s)"
          % (len(tr["mat"]["signs"]),
             ", ".join("%s %s" % (s.get("colour"), s.get("label"))
                       for s in tr["mat"]["signs"])))
    print("  robot   %.1f x %.1f cm, from %s"
          % (cfg["robot"]["len_cm"], cfg["robot"]["wid_cm"], cfg["robot"]["source"]))

    trace_blob = json.dumps(tr, separators=(",", ":"))
    meta_blob = json.dumps(page_meta, separators=(",", ":"))
    try:
        page = build_page(trace_blob, meta_blob)
    except (IOError, OSError, ValueError) as exc:
        print("  FAIL    %s" % exc)
        return 1

    out = args.out
    if os.path.dirname(out):
        os.makedirs(os.path.dirname(out), exist_ok=True)
    with open(out, "w") as fh:
        fh.write(page)
    print("  wrote   %s (%.0f KB, self-contained -- no network, opens from file://)"
          % (_rel(out), os.path.getsize(out) / 1024.0))
    if is_sample:
        print("  REMINDER: built from the SYNTHETIC SAMPLE. Rerun once "
              "plots/script_run.json exists.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
