"""Render one demo as an animation, PLAYED BACK AT REAL SPEED.

    python3 sim/visualize.py                     -> plots/pursuit_demo.gif
    python3 sim/visualize.py --seed 7 --out foo.gif
    python3 sim/visualize.py --speed 2           -> 2x, and the title says so
    python3 sim/visualize.py --json trace.json   -> raw trajectory data

REAL TIME MEANS REAL TIME
-------------------------
One second of GIF is one second on the mat. The simulator decides at 5 Hz, too
choppy to watch, so positions are interpolated up to the output frame rate and
the frame COUNT is fixed at duration * fps. A 20 second patrol phase takes 20
seconds to watch.

That is the point of this file. A sped-up animation would hide the one thing
worth checking before anybody builds anything: whether a lap really takes as
long as the geometry and the motor speeds say it should.

GEOMETRY WARNING
----------------
config/mat_config.json's `layout` section says node coordinates are "for plotting only -
NEVER enters a policy computation", and that stays true here: this file reads NODE_XY and
reconstructs a rounded-rectangle rim purely to have somewhere to draw dots. The policy,
the distances and the state encoding never see any of it.

The corner radius is DERIVED, not measured. Rim nodes sit at the midpoints of a
24 x 37.1 inch rounded rectangle, so a quarter arc spans

    (half_w - r) + (pi*r/4)*2/2 + (half_h - r)  =  half_w + half_h - r*(2 - pi/2)

Setting that equal to the configured ARC_N_E of 28.825 gives r = 4.02 inches. That the
number falls out consistent with the configured arc length is a self-consistency check on
the reconstruction, NOT confirmation that the real mat has a 4.02 inch corner -- nobody
has put a tape measure on it. See docs/mat_graph_provisional.md.
"""

import argparse
import json
import math
import os
import random
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import animation
from matplotlib.patches import Circle, FancyBboxPatch, Polygon

if __package__ in (None, ""):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from sim import config, mat
from sim.env import Demo, COPS, ROBBERS, N_AGENTS

sys.path.insert(0, os.path.join(
    os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "robot"))
import rules   # noqa: E402  -- the shipped logic; imported here for its phase codes

PLOT_DIR = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "plots")
RUNS_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "runs")

#: Samples per quarter arc when discretising the rim into a polyline. High enough that
#: the arclength lookup is accurate to well under a robot radius.
ARC_SAMPLES = 240

COP_COLOR = "#1f6fd0"
ROBBER_COLOR = "#d33b3b"
TRAPPED_COLOR = "#9aa0a6"
BANK_COLOR = "#f0c674"


# --------------------------------------------------------------------------------------
# GEOMETRY  (drawing only)
# --------------------------------------------------------------------------------------

def _corner_radius(half_w, half_h, arc_len):
    """Radius that makes a quarter of the rounded rect equal arc_len. See module docstring."""
    k = 2.0 - math.pi / 2.0
    r = (half_w + half_h - arc_len) / k
    return max(0.0, min(r, min(half_w, half_h)))


def build_rim():
    """Polyline for each of the four arcs, as (xs, ys, cumulative_length).

    Walks midpoint -> straight -> quarter circle -> straight -> next midpoint, which is
    what a rounded rectangle actually is. Returns a dict keyed by arc edge id.
    """
    half_w = abs(config.NODE_XY["E"][0])
    half_h = abs(config.NODE_XY["N"][1])
    r = _corner_radius(half_w, half_h, config.ARC_N_E)

    # Corner centres, in the order each arc passes them.
    # Arc 0 = N->E (top, then top-right corner, then right side), and so on clockwise.
    corners = {
        0: (half_w - r, half_h - r),     # top-right
        1: (half_w - r, -(half_h - r)),  # bottom-right
        2: (-(half_w - r), -(half_h - r)),  # bottom-left
        3: (-(half_w - r), half_h - r),  # top-left
    }
    # (start point, end point, corner angle sweep) per arc.
    specs = {
        0: ((0.0, half_h), (half_w, 0.0), 90.0, 0.0),
        1: ((half_w, 0.0), (0.0, -half_h), 0.0, -90.0),
        2: ((0.0, -half_h), (-half_w, 0.0), -90.0, -180.0),
        3: ((-half_w, 0.0), (0.0, half_h), 180.0, 90.0),
    }

    rim = {}
    for e, (p0, p1, a0, a1) in specs.items():
        cx, cy = corners[e]
        xs, ys = [p0[0]], [p0[1]]
        # straight run into the corner
        sx, sy = cx + r * math.cos(math.radians(a0)), cy + r * math.sin(math.radians(a0))
        xs.append(sx); ys.append(sy)
        # the quarter circle
        for i in range(1, ARC_SAMPLES + 1):
            a = math.radians(a0 + (a1 - a0) * i / ARC_SAMPLES)
            xs.append(cx + r * math.cos(a))
            ys.append(cy + r * math.sin(a))
        xs.append(p1[0]); ys.append(p1[1])

        cum = [0.0]
        for i in range(1, len(xs)):
            cum.append(cum[-1] + math.hypot(xs[i] - xs[i - 1], ys[i] - ys[i - 1]))
        rim[e] = (xs, ys, cum)
    return rim


RIM = build_rim()


def edge_xy(de, frac):
    """(x, y) for a directed edge at fraction `frac` along it. Drawing only."""
    e = de // 2
    reverse = (de % 2) == 1
    t = 1.0 - frac if reverse else frac

    if e in RIM:
        xs, ys, cum = RIM[e]
        target = t * cum[-1]
        lo, hi = 0, len(cum) - 1
        while lo < hi - 1:
            mid = (lo + hi) // 2
            if cum[mid] <= target:
                lo = mid
            else:
                hi = mid
        span = cum[hi] - cum[lo]
        u = 0.0 if span <= 0 else (target - cum[lo]) / span
        return (xs[lo] + u * (xs[hi] - xs[lo]), ys[lo] + u * (ys[hi] - ys[lo]))

    # Spokes are straight.
    a, b = mat.EDGES[e]
    ax, ay = config.NODE_XY[mat.NODE_NAMES[a]]
    bx, by = config.NODE_XY[mat.NODE_NAMES[b]]
    return (ax + t * (bx - ax), ay + t * (by - ay))
# --------------------------------------------------------------------------------------
# RECORD
# --------------------------------------------------------------------------------------

def edge_heading(de, frac):
    """Unit heading at a point on a road, sampled from the rim polyline itself.

    Taken either side of the point rather than from the node-to-node chord: the
    arcs curve, so on a corner the chord points somewhere the robot is not
    actually facing.
    """
    lo = max(0.0, frac - 0.01)
    hi = min(1.0, frac + 0.01)
    x0, y0 = edge_xy(de, lo)
    x1, y1 = edge_xy(de, hi)
    dx, dy = x1 - x0, y1 - y0
    n = math.hypot(dx, dy)
    if n < 1e-9:
        return 1.0, 0.0
    return dx / n, dy / n


def park_off_road(x, y, hx, hy):
    """Shift a robot off the line and into the building beside it.

    A robber waiting in the bank is modelled as OFF the track -- it blocks
    nobody and cannot be captured -- so drawing it sitting on the white line
    would contradict the thing the model is asserting. Offset perpendicular to
    the road, toward the mat centre, which is where the building is.
    """
    px, py = -hy, hx                      # left of travel
    if px * x + py * y > 0.0:             # pick whichever side faces inward
        px, py = -px, -py
    d = config.ROBOT_WID_IN * 1.15
    return x + px * d, y + py * d


def quadrant_rect(x, y):
    """The building rectangle in the quadrant containing (x, y), as (x0, y0, w, h).

    The centre cross carves the mat into four quadrants and each holds one
    building, inset BUILDING_INSET_IN from the road centrelines either side of
    it. Drawing only.
    """
    half_w = abs(config.NODE_XY["E"][0])
    half_h = abs(config.NODE_XY["N"][1])
    inset = config.BUILDING_INSET_IN
    sx = 1.0 if x >= 0 else -1.0
    sy = 1.0 if y >= 0 else -1.0
    x0, x1 = sx * inset, sx * (half_w - inset)
    y0, y1 = sy * inset, sy * (half_h - inset)
    return min(x0, x1), min(y0, y1), abs(x1 - x0), abs(y1 - y0)


def stop_line_marks():
    """A stop line across every approach to every SIGNED junction.

    Signed junctions come from config.SIGN_NODES -- the same hand-placed list
    the robots' SIGN_AT_NODE table is baked from, so a line is drawn exactly
    where rules.at_sign_line() starts returning true rather than somewhere
    that merely looks about right.
    """
    signed = set(mat.NODE_NAMES.index(n) for n in config.SIGN_NODES)
    marks = []
    for de in range(mat.N_DIRECTED):
        if mat.de_head(de) not in signed:
            continue
        L = mat.de_length(de)
        if L <= config.STOP_LINE_IN:
            continue
        frac = (L - config.STOP_LINE_IN) / L
        x, y = edge_xy(de, frac)
        hx, hy = edge_heading(de, frac)
        marks.append((x, y, -hy, hx))
    return marks


def bank_geometry():
    """Where the bank is, where its robbers stand, and where they join the track.

    The bank is a BUILDING -- one of the four rectangles the centre cross carves
    out -- and NOT a spot on the road. That distinction is load-bearing rather
    than cosmetic: env.Demo starts both robbers with on_track False, so while
    they are in the bank they block nobody, cannot be targeted and cannot be
    captured. Drawing the bank as a marker sitting on the white line, which is
    what this file used to do, asserted the opposite of what the model does.

    The road point returned is only the place the robbers drive onto the line
    when the base station calls PURSUIT.

    Which building it is falls out of the parked position rather than being
    named, so the highlighted rectangle and the drawn robots can never end up in
    different quadrants after a config edit.
    """
    ex, ey = edge_xy(config.BANK_EDGE * 2, config.BANK_FRAC)
    hx, hy = edge_heading(config.BANK_EDGE * 2, config.BANK_FRAC)
    px, py = park_off_road(ex, ey, hx, hy)
    return (ex, ey), (px, py), quadrant_rect(px, py)


def wrap180(deg):
    """Fold an angle difference into (-180, 180]. Used everywhere two headings
    are blended, so a swing from 170 to -170 goes the short way round (20
    degrees) instead of the long way (340)."""
    d = (deg + 180.0) % 360.0 - 180.0
    if d <= -180.0:
        d += 360.0
    return d


def agent_pose(f, i):
    """(x, y, heading in degrees) for one agent in one recorded frame.

    Heading is NOT simply "along the road". It used to be, and that made a turn
    literally undrawable: the sprite faced one way in one frame and ninety
    degrees round in the next, with the car never seen swinging. Two cases put
    the nose somewhere the road does not.

      PIVOT   the robot is stopped at a junction, part-way through the swing.
              env records the signed sweep and how far through it is, so the
              heading is the FINAL road bearing wound back by whatever is left.
              That way the last frame of a pivot lands exactly on the tangent
              and there is no seam where the manoeuvre hands back over.
      BANK    the robber is somewhere between its parking spot inside the
              building and the white line, nose coming round from pointing out
              of the building to pointing along the road. Progress 0 is parked,
              which is what it is for the whole of PATROL.
    """
    de, frac = f["de"][i], f["frac"][i]
    x, y = edge_xy(de, frac)
    hx, hy = edge_heading(de, frac)
    road_deg = math.degrees(math.atan2(hy, hx))

    man = f["man"][i]
    p = f["man_p"][i]

    if man == 1:
        return x, y, road_deg - f["man_deg"][i] * (1.0 - p)

    if man == 2:
        px, py = park_off_road(x, y, hx, hy)
        # Parked facing OUT of the building, which is the way it has to leave.
        out_deg = math.degrees(math.atan2(y - py, x - px))
        return (px + (x - px) * p,
                py + (y - py) * p,
                out_deg + wrap180(road_deg - out_deg) * p)

    return x, y, road_deg


def record(seed):
    """Run one demo, keeping a frame per decision."""
    d = Demo(seed=seed)
    d.run(record=True)

    frames = []
    for f in d.frames:
        agents = []
        for i in range(N_AGENTS):
            x, y, deg = agent_pose(f, i)
            agents.append({
                "id": i,
                "team": "cop" if i in COPS else "robber",
                "x": round(x, 3), "y": round(y, 3),
                "deg": round(deg, 2),
                "active": bool(f["active"][i]),
                "on_track": bool(f["on_track"][i]),
                "in_range": f["in_range"][i],
                "turning": f["man"][i] == 1,
            })
        frames.append({
            "t": round(f["t"], 3),
            "phase": f["phase"],
            "caught": f["caught"],
            "agents": agents,
        })

    # Phase edges taken straight off the Demo rather than reconstructed from the
    # frames. The press lands somewhere different in every run, and the alarm in
    # particular is NOT recoverable from a phase code: the button only ARMS the
    # robbers, who wait for their own gap in traffic before they move.
    summary = {
        "seed": seed,
        "caught": len([r for r in ROBBERS if not d.active[r]]),
        "duration": d.t,
        "captures": [(int(i), round(t, 2)) for i, t in d.captures],
        "t_pursuit": d.t_pursuit,
        "t_alarm": d.t_alarm,
        "pivots": sum(d.pivots),
        "pivot_s": round(sum(d.pivot_s), 2),
    }
    return frames, summary


def interpolate(frames, fps):
    """Resample decision frames to `fps` frames per second of SIMULATED time.

    Output length is duration * fps by construction, so writing the GIF at that
    same fps reproduces the original timeline exactly. That is the whole
    real-time guarantee, and it survives any later change to DECISION_HZ.

    Interpolating in x/y rather than along the graph is safe because a junction
    crossing is continuous in x/y: both roads meet at the same node.
    """
    if len(frames) < 2:
        return frames
    t0, t1 = frames[0]["t"], frames[-1]["t"]
    n_out = max(2, int(round((t1 - t0) * fps)))
    out = []
    j = 0
    for k in range(n_out + 1):
        t = t0 + (t1 - t0) * k / n_out
        while j + 1 < len(frames) - 1 and frames[j + 1]["t"] <= t:
            j += 1
        a, b = frames[j], frames[j + 1]
        span = b["t"] - a["t"]
        u = 0.0 if span <= 0 else (t - a["t"]) / span
        agents = []
        for ia, ib in zip(a["agents"], b["agents"]):
            # Discrete facts (alive, on the track) take the EARLIER frame's
            # value, so a capture is drawn at the moment it is declared rather
            # than a fraction of a frame early.
            #
            # Heading IS interpolated, and by the short way round. It used to
            # snap to the later frame, which at 5 Hz means a pivot arrives in
            # three 30-degree jumps -- the manoeuvre is timed correctly and
            # still looks instantaneous. Lerping the raw number instead of the
            # difference would send a car crossing due west the long way round
            # the compass.
            agents.append({
                "id": ia["id"], "team": ia["team"],
                "x": ia["x"] + u * (ib["x"] - ia["x"]),
                "y": ia["y"] + u * (ib["y"] - ia["y"]),
                "deg": ia["deg"] + u * wrap180(ib["deg"] - ia["deg"]),
                "active": ia["active"],
                "on_track": ia["on_track"],
                "in_range": ia["in_range"],
                "turning": ia["turning"],
            })
        out.append({"t": t, "phase": a["phase"],
                    "caught": a["caught"], "agents": agents})
    return out



# --------------------------------------------------------------------------------------
# RENDER
# --------------------------------------------------------------------------------------

def _rounded_rect_path(half_w, half_h, r, n=40):
    """Outline of a rounded rectangle as (xs, ys), used for the loop and the mat border."""
    pts = []
    corners = ((half_w - r, half_h - r, 0.0, 90.0),
               (-(half_w - r), half_h - r, 90.0, 180.0),
               (-(half_w - r), -(half_h - r), 180.0, 270.0),
               (half_w - r, -(half_h - r), 270.0, 360.0))
    for cx, cy, a0, a1 in corners:
        for i in range(n + 1):
            ang = math.radians(a0 + (a1 - a0) * i / n)
            pts.append((cx + r * math.cos(ang), cy + r * math.sin(ang)))
    pts.append(pts[0])
    return [p[0] for p in pts], [p[1] for p in pts]


def _band_marks():
    """Blue approach bands: BAND_LEAD_IN before every junction, on every road into it.

    These are the stripes visible on the mat photo. Each one is drawn perpendicular to the
    road it crosses, so its position is derived from the same arclength parameterisation
    the agents use rather than being placed by hand.
    """
    marks = []
    lead = config.BAND_LEAD_IN
    for de in range(mat.N_DIRECTED):
        L = mat.de_length(de)
        if L <= lead:
            continue
        frac = (L - lead) / L
        x, y = edge_xy(de, frac)
        x2, y2 = edge_xy(de, min(1.0, frac + 0.01))
        dx, dy = x2 - x, y2 - y
        n = math.hypot(dx, dy)
        if n < 1e-9:
            continue
        marks.append((x, y, -dy / n, dx / n))       # position + unit normal
    return marks


def draw_mat(ax):
    """The mat as photographed: navy field, gold border, white line-follow tape, blue
    approach bands, and four buildings in the quadrants the centre cross carves out.

    Every dimension is read from config -- the road width is the real tape width, and the
    buildings are inset from the road centrelines rather than placed by eye, so the
    drawing cannot drift away from the geometry the sim actually uses.
    """
    half_w = abs(config.NODE_XY["E"][0])
    half_h = abs(config.NODE_XY["N"][1])
    r_loop = _corner_radius(half_w, half_h, config.ARC_N_E)
    margin = config.MAT_MARGIN_IN
    bw = config.BORDER_WIDTH_IN

    # ---- gold border and navy field
    ox, oy = _rounded_rect_path(half_w + margin + bw, half_h + margin + bw,
                                r_loop + margin + bw)
    ax.fill(ox, oy, color=config.BORDER_COLOR, zorder=0)
    ix, iy = _rounded_rect_path(half_w + margin, half_h + margin, r_loop + margin)
    ax.fill(ix, iy, color=config.FIELD_COLOR, zorder=0)

    # ---- buildings, one per quadrant of the centre cross
    inset = config.BUILDING_INSET_IN
    (ebx, eby), _, bank_rect = bank_geometry()
    for sx in (-1, 1):
        for sy in (-1, 1):
            x0 = sx * inset
            y0 = sy * inset
            x1 = sx * (half_w - inset)
            y1 = sy * (half_h - inset)
            rx, ry = min(x0, x1), min(y0, y1)
            rw, rh = abs(x1 - x0), abs(y1 - y0)
            is_bank = abs(rx - bank_rect[0]) < 1e-6 and abs(ry - bank_rect[1]) < 1e-6
            ax.add_patch(FancyBboxPatch(
                (rx, ry), rw, rh,
                boxstyle="round,pad=0,rounding_size=%f" % config.BUILDING_CORNER_IN,
                facecolor=config.BUILDING_COLOR, edgecolor="none", zorder=1))
            # inner plate, like the signage panels on the real mat
            pad = config.BUILDING_CORNER_IN
            ax.add_patch(FancyBboxPatch(
                (rx + pad, ry + pad),
                max(0.1, rw - 2 * pad), max(0.1, rh - 2 * pad),
                boxstyle="round,pad=0,rounding_size=%f" % (config.BUILDING_CORNER_IN * 0.5),
                facecolor="#5c4708" if is_bank else config.BUILDING_FACE_COLOR,
                edgecolor="none", alpha=0.9, zorder=2))

    # ---- white roads, drawn at the real tape width
    lw = _pts_per_inch(ax) * config.LINE_WIDTH_IN
    for e in mat.ARC_EDGES:
        xs, ys, _ = RIM[e]
        ax.plot(xs, ys, color=config.LINE_COLOR, linewidth=lw,
                solid_capstyle="round", zorder=3)
    for e in range(len(mat.EDGES)):
        if e in RIM:
            continue
        a, b = mat.EDGES[e]
        ax.plot(*zip(config.NODE_XY[mat.NODE_NAMES[a]], config.NODE_XY[mat.NODE_NAMES[b]]),
                color=config.LINE_COLOR, linewidth=lw, solid_capstyle="round", zorder=3)

    # ---- blue junction approach bands
    bl = _pts_per_inch(ax) * config.BAND_WIDTH_IN
    half = config.LINE_WIDTH_IN * 1.7
    for x, y, nx, ny in _band_marks():
        ax.plot([x - nx * half, x + nx * half], [y - ny * half, y + ny * half],
                color=config.BAND_COLOR, linewidth=bl, solid_capstyle="butt", zorder=4)

    # ---- the bank. It is the BUILDING, drawn above with a dark face; the only thing
    # marked on the road is the short tick where the robbers join the line. The old
    # version put a filled dot on the white line, which read as "the bank is a parking
    # spot on the track" -- the exact opposite of what env.Demo models.
    ax.annotate(config.BANK_LABEL,
                (bank_rect[0] + bank_rect[2] / 2.0, bank_rect[1] + bank_rect[3] / 2.0),
                ha="center", va="center", fontsize=8,
                color=config.BUILDING_COLOR, fontweight="bold", zorder=5)
    hx, hy = edge_heading(config.BANK_EDGE * 2, config.BANK_FRAC)
    nx, ny = -hy, hx
    tick = config.LINE_WIDTH_IN * 1.6
    ax.plot([ebx - nx * tick, ebx + nx * tick], [eby - ny * tick, eby + ny * tick],
            color="#5c4708", linewidth=_pts_per_inch(ax) * config.LINE_WIDTH_IN * 0.9,
            solid_capstyle="butt", zorder=5)

    # ---- the stop signs: a red post dot at every signed junction and a stop
    # line across each of its approaches. The signs are what the HuskyLens
    # looks for, and they are the only thing in this project the camera is
    # ever pointed at. Placement follows config.SIGN_NODES -- the hand-placed
    # scenery list the robots' own SIGN_AT_NODE table is baked from.
    slw = _pts_per_inch(ax) * config.LINE_WIDTH_IN
    half = config.LINE_WIDTH_IN * 1.7
    for x, y, nx, ny in stop_line_marks():
        ax.plot([x - nx * half, x + nx * half], [y - ny * half, y + ny * half],
                color=config.STOP_SIGN_COLOR, linewidth=slw,
                solid_capstyle="butt", zorder=4)
    for name in config.SIGN_NODES:
        ax.add_patch(Circle(config.NODE_XY[name], config.LINE_WIDTH_IN * 1.15,
                            facecolor=config.STOP_SIGN_COLOR,
                            edgecolor=config.LINE_COLOR, lw=0.7, zorder=5))


def _pts_per_inch(ax):
    """Matplotlib linewidth (points) that equals one mat-inch at the current axes scale.

    Without this the road width is a magic number that silently stops matching the
    geometry the moment the figure size or limits change.
    """
    fig = ax.get_figure()
    bbox = ax.get_window_extent().transformed(fig.dpi_scale_trans.inverted())
    x0, x1 = ax.get_xlim()
    return bbox.width * 72.0 / max(1e-9, (x1 - x0))


def _draw_robot(ax, x, y, deg, color, zorder):
    """One robot as an oriented footprint with a nose, sized from the real datasheet
    dimensions in config. Returns the patch so it can be updated per frame."""
    poly = Polygon(_robot_outline(x, y, deg), closed=True, facecolor=color,
                   edgecolor="white", linewidth=1.0, zorder=zorder)
    ax.add_patch(poly)
    return poly


def _robot_outline(x, y, deg):
    """Body corners for a robot centred at (x, y) facing `deg` degrees.

    A pentagon: rectangular body with a pointed nose, so heading is readable at a glance.
    Dimensions come from config.ROBOT_LEN_IN / ROBOT_WID_IN, which are the same numbers
    COLLISION_DIST is derived from -- what you see is what collides.
    """
    a = math.radians(deg)
    ux, uy = math.cos(a), math.sin(a)   # forward
    px, py = -uy, ux                    # left
    hl = config.ROBOT_LEN_IN / 2.0
    hwid = config.ROBOT_WID_IN / 2.0
    # The nose sits AT +hl, not beyond it, so the drawn body measures exactly
    # ROBOT_LEN_IN x ROBOT_WID_IN. An earlier version put the nose at 1.35*hl,
    # drawing a 5.55 in robot while the caption and COLLISION_DIST both said
    # 4.72 -- a drawing that overstates the footprint is exactly the sort of
    # quiet lie this project is meant not to tell.
    pts = [(-hl, -hwid), (hl * 0.45, -hwid), (hl, 0.0), (hl * 0.45, hwid), (-hl, hwid)]
    return [(x + a * ux + b * px, y + a * uy + b * py) for a, b in pts]

def render_gif(frames, summary, out_path, fps, speed):
    half_w = abs(config.NODE_XY["E"][0]) + 7
    half_h = abs(config.NODE_XY["N"][1]) + 9

    fig, ax = plt.subplots(figsize=(9.0, 6.4))
    fig.patch.set_facecolor(config.FIELD_COLOR)
    ax.set_xlim(-half_w, half_w)
    ax.set_ylim(-half_h, half_h)
    ax.set_aspect("equal")
    ax.axis("off")
    draw_mat(ax)

    # NOTHING IS DRAWN BETWEEN A COP AND A ROBBER. There used to be a link on
    # every in-range pair, and it was read -- correctly -- as one car seeing
    # another. These cars do not see each other. The HuskyLens runs
    # COLOR_RECOGNITION and answers one question, "is there red in front of me",
    # which is the stop sign; every position anybody has comes off the radio,
    # from all four cars, all the time, whether or not anything is in view.
    #
    # The capture condition is still shown, but on the ROBBER, where it belongs:
    # a robber with both cops inside CAPTURE_RADIUS_IN gets a heavy outline.
    # That is a statement about the rule, not about anybody's line of sight.
    bodies, labels = [], []
    for a in frames[0]["agents"]:
        c = config.COP_COLOR if a["team"] == "cop" else config.ROBBER_COLOR
        bodies.append(_draw_robot(ax, a["x"], a["y"], a["deg"], c, 6))
        labels.append(ax.annotate("", (0, 0), ha="center", va="center", fontsize=6.5,
                                  color="white", fontweight="bold", zorder=7))

    speed_note = "real time" if abs(speed - 1.0) < 1e-6 else "%.3gx speed" % speed
    ax.set_title("Pursuit City  --  2 cops, 2 robbers  (%s)" % speed_note,
                 fontsize=11, color="white", pad=12)
    hud = ax.annotate("", (0, -half_h + 2.0), ha="center", fontsize=9, color="white")

    def update(k):
        f = frames[k]
        live = f["phase"] == rules.PHASE_PURSUIT
        for j, a in enumerate(f["agents"]):
            bodies[j].set_xy(_robot_outline(a["x"], a["y"], a["deg"]))
            if not a["active"]:
                bodies[j].set_facecolor(config.CORPSE_COLOR)
                bodies[j].set_alpha(1.0)
            elif not a["on_track"]:
                bodies[j].set_alpha(0.35)      # still on the bank building
            else:
                bodies[j].set_alpha(1.0)
            # Both cops within the radius, and the rule actually in force. One
            # hold away from an arrest. Being close during PATROL is a fact
            # about distance and nothing more, so it gets no outline.
            pinned = (a["team"] == "robber" and a["active"]
                      and a["in_range"] == 3 and live)
            bodies[j].set_edgecolor(config.ROBBER_COLOR if pinned else "white")
            bodies[j].set_linewidth(2.2 if pinned else 1.0)
            labels[j].set_position((a["x"], a["y"]))
            labels[j].set_text(("C" if a["team"] == "cop" else "R")
                               + str(a["id"] % 2 + 1))

        if f["phase"] == rules.PHASE_PATROL:
            phase = "PATROL  --  laps, hub circuits and stop signs; press to raise the alarm"
        elif f["phase"] == rules.PHASE_DONE:
            phase = "DONE  --  both robbers in custody"
        else:
            phase = "PURSUIT  --  signs waived, robbers picking their moment"
        hud.set_text("t = %5.1f s      %s      caught: %d / %d"
                     % (f["t"], phase, f["caught"], config.N_ROBBERS))
        return bodies + labels + [hud]

    anim = animation.FuncAnimation(fig, update, frames=len(frames),
                                   interval=1000.0 / fps, blit=False)
    os.makedirs(os.path.dirname(out_path) or ".", exist_ok=True)
    anim.save(out_path, writer=animation.PillowWriter(fps=fps),
              savefig_kwargs={"facecolor": config.FIELD_COLOR})
    plt.close(fig)
    return out_path


def main():
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--seed", type=int, default=config.SEED)
    p.add_argument("--fps", type=int, default=15,
                   help="output frame rate; playback stays real-time at any value")
    p.add_argument("--speed", type=float, default=1.0,
                   help="playback multiplier. 1.0 = real time, and the title says "
                        "which you are looking at")
    p.add_argument("--out", default=os.path.join(PLOT_DIR, "pursuit_demo.gif"))
    p.add_argument("--json", default=None, help="also write raw trajectory JSON")
    args = p.parse_args()

    print("Recording demo, seed %d" % args.seed)
    frames, summary = record(args.seed)
    sim_seconds = frames[-1]["t"]
    smooth = interpolate(frames, args.fps / max(1e-9, args.speed))
    print("  %d decisions over %.1f simulated seconds -> %d frames"
          % (len(frames), sim_seconds, len(smooth)))
    print("  caught %d/%d;  captures at %s"
          % (summary["caught"], config.N_ROBBERS,
             ", ".join("%.1fs" % t for _, t in summary["captures"]) or "none"))

    if args.json:
        os.makedirs(os.path.dirname(args.json) or ".", exist_ok=True)
        with open(args.json, "w") as fh:
            json.dump({"summary": summary, "frames": frames}, fh)
        print("  wrote %s" % args.json)

    out = render_gif(smooth, summary, args.out, args.fps, args.speed)
    playback = len(smooth) / float(args.fps)
    print("  wrote %s" % out)
    print("  playback %.1f s for %.1f s of mat time  (%.3gx)"
          % (playback, sim_seconds, sim_seconds / max(1e-9, playback)))
    return 0


if __name__ == "__main__":
    sys.exit(main())
