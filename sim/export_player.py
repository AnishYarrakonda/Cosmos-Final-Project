"""Export mat geometry plus a handful of recorded demos, and build the web player.

    python3 -m sim.export_player      -> plots/player_data.json + plots/player.html
    python3 -m sim.export_player --scan 120

WHAT THIS IS FOR
----------------
`sim/visualize.py` renders one demo to a GIF. This writes the same recording out
as data so a browser can scrub it, which is the difference between "watch the
demo" and "check the frame where it went wrong".

It contains NO policy and NO physics. Every frame comes from env.Demo, which
gets every decision from robot/rules.py, and the geometry comes from the same
`visualize` helpers the GIF uses -- so the player and the GIF cannot disagree
about where a road is.

The page is `sim/player_template.html` with the JSON substituted in. It has to
be one self-contained file: the published page runs under a CSP that blocks
every external request, so there is nothing for it to fetch at runtime.

SCENARIO PICKING
----------------
The exported runs are CHOSEN BY MEASUREMENT, not hardcoded. A scan of `--scan`
seeds -- split across TWO seed families, because on their own they disagree by a
point and a half -- picks:

  * reference   the run whose second capture is closest to the median
  * long chase  the widest gap between the two captures
  * held        the longest a robber waited in the bank for the street to clear
  * obstacle    a run in which somebody actually had to reroute round a blockage

Hardcoding seeds would quietly become cherry-picking the moment a rule changed;
this way the exported runs are always representative of the current rules.py, and
the header carries the population stats they were drawn from.

GEOMETRY WARNING
----------------
Node coordinates are for drawing only and never enter a policy computation. The
corner radius is derived so a quarter arc matches the configured ARC_N_E; that
is a self-consistency check on the reconstruction, not a tape measurement. See
docs/mat_graph_provisional.md.
"""

import argparse
import json
import math
import os
import sys

if __package__ in (None, ""):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from sim import config, mat, visualize                    # noqa: E402
from sim.env import Demo, COPS, ROBBERS, N_AGENTS         # noqa: E402

sys.path.insert(0, os.path.join(
    os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "robot"))
import rules                                              # noqa: E402

PLOT_DIR = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "plots")
TEMPLATE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "player_template.html")

#: The one token the template hands over to this file. A comment rather than a bare
#: name so the template stays valid, runnable JavaScript on its own.
PLACEHOLDER = "/*__PURSUIT_DATA__*/null"

#: Points kept per arc when the rim polyline is written out. visualize samples each
#: quarter arc 240 times for an accurate arclength lookup; the browser only has to
#: draw it, and 48 is already under a tenth of a robot width of chord error.
RIM_POINTS = 48


# --------------------------------------------------------------------------------------
# GEOMETRY
# --------------------------------------------------------------------------------------

def _thin(xs, ys, keep):
    """Every nth point of a polyline, endpoints always kept."""
    n = len(xs)
    if n <= keep:
        idx = range(n)
    else:
        idx = sorted(set([int(round(i * (n - 1) / float(keep - 1))) for i in range(keep)]))
    return [[round(xs[i], 3), round(ys[i], 3)] for i in idx]


def geometry():
    """Everything the browser needs to draw the mat, in mat inches.

    Deliberately the same numbers `draw_mat` uses -- road width is the real tape
    width, buildings are inset from road centrelines, the bank is a building
    rather than a spot on the track.
    """
    half_w = abs(config.NODE_XY["E"][0])
    half_h = abs(config.NODE_XY["N"][1])
    r_loop = visualize._corner_radius(half_w, half_h, config.ARC_N_E)

    arcs = []
    for e in sorted(visualize.RIM):
        xs, ys, _ = visualize.RIM[e]
        arcs.append(_thin(xs, ys, RIM_POINTS))

    spokes = []
    for e in range(len(mat.EDGES)):
        if e in visualize.RIM:
            continue
        a, b = mat.EDGES[e]
        ax, ay = config.NODE_XY[mat.NODE_NAMES[a]]
        bx, by = config.NODE_XY[mat.NODE_NAMES[b]]
        spokes.append([[ax, ay], [bx, by]])

    (ex, ey), (px, py), bank_rect = visualize.bank_geometry()
    # The tick across the road where the robbers join the line, as endpoints, so the
    # browser never has to re-derive a road normal it would get subtly wrong on a curve.
    hx, hy = visualize.edge_heading(config.BANK_EDGE * 2, config.BANK_FRAC)
    tk = config.LINE_WIDTH_IN * 1.6
    bank_tick = [[round(ex + hy * tk, 3), round(ey - hx * tk, 3)],
                 [round(ex - hy * tk, 3), round(ey + hx * tk, 3)]]

    inset = config.BUILDING_INSET_IN
    buildings = []
    for sx in (-1, 1):
        for sy in (-1, 1):
            x0, x1 = sx * inset, sx * (half_w - inset)
            y0, y1 = sy * inset, sy * (half_h - inset)
            rx, ry = min(x0, x1), min(y0, y1)
            buildings.append({
                "x": round(rx, 3), "y": round(ry, 3),
                "w": round(abs(x1 - x0), 3), "h": round(abs(y1 - y0), 3),
                "bank": abs(rx - bank_rect[0]) < 1e-6 and abs(ry - bank_rect[1]) < 1e-6,
            })

    bands = []
    for x, y, nx, ny in visualize._band_marks():
        bands.append([round(x, 3), round(y, 3), round(nx, 4), round(ny, 4)])

    stop_lines = []
    for x, y, nx, ny in visualize.stop_line_marks():
        stop_lines.append([round(x, 3), round(y, 3), round(nx, 4), round(ny, 4)])

    return {
        "half_w": half_w, "half_h": half_h, "corner_r": round(r_loop, 3),
        "arcs": arcs,
        "spokes": spokes,
        "buildings": buildings,
        "bands": bands,
        "stop_lines": stop_lines,
        "hub": [round(config.NODE_XY["C"][0], 3), round(config.NODE_XY["C"][1], 3)],
        "nodes": {k: [round(v[0], 3), round(v[1], 3)] for k, v in config.NODE_XY.items()},
        "bank_exit": [round(ex, 3), round(ey, 3)],
        "bank_tick": bank_tick,
        "bank_park": [round(px, 3), round(py, 3)],
        "bank_label": config.BANK_LABEL,
        "margin": config.MAT_MARGIN_IN,
        "border": config.BORDER_WIDTH_IN,
        "line_w": config.LINE_WIDTH_IN,
        "band_w": config.BAND_WIDTH_IN,
        "corner_in": config.BUILDING_CORNER_IN,
        "robot_len": config.ROBOT_LEN_IN,
        "robot_wid": config.ROBOT_WID_IN,
        "capture_r": config.CAPTURE_RADIUS_IN,
        "colors": {
            "field": config.FIELD_COLOR, "line": config.LINE_COLOR,
            "band": config.BAND_COLOR, "building": config.BUILDING_COLOR,
            "building_face": config.BUILDING_FACE_COLOR, "border": config.BORDER_COLOR,
            "cop": config.COP_COLOR, "robber": config.ROBBER_COLOR,
            "corpse": config.CORPSE_COLOR, "stop": config.STOP_SIGN_COLOR,
        },
    }


# --------------------------------------------------------------------------------------
# RECORDING
# --------------------------------------------------------------------------------------

#: Row layout, per frame: [t, phase, phase, caught] then 4 numbers per agent.
#: The second phase column is a duplicate: the old model had separate cop and
#: robber phases, the two-mode demo has one, and keeping the column keeps every
#: row offset in the template unchanged.
#: Flat arrays rather than objects because the object form was 4x the bytes for
#: the same information, and this file is embedded in a web page.
AGENT_STRIDE = 4
FLAG_ACTIVE = 1
FLAG_ON_TRACK = 2
#: Stopped at a junction, part-way through a pivot. Exported so the readout can
#: say "turning" instead of inferring "stopped" from two positions and being
#: unable to tell a pivot from a stop sign.
FLAG_TURNING = 4
#: Bits 3 and up are Demo.in_range_mask -- who on the OTHER team is inside the
#: capture radius right now. Packed into the same integer rather than given its
#: own array because it is one more small number per agent per frame.
IN_RANGE_SHIFT = 3


def encode(seed):
    """One demo as (rows, summary). Positions in mat inches, heading in degrees.

    Heading is kept to one decimal rather than rounded to whole degrees: a pivot
    is 90 degrees in 450 ms, and at 5 Hz that is barely two rows, so every bit of
    it that survives quantisation is a bit the browser does not have to invent.
    """
    frames, summary = visualize.record(seed)
    rows = []
    for f in frames:
        row = [round(f["t"], 2), f["phase"], f["phase"], f["caught"]]
        for a in f["agents"]:
            flags = 0
            if a["active"]:
                flags |= FLAG_ACTIVE
            if a["on_track"]:
                flags |= FLAG_ON_TRACK
            if a["turning"]:
                flags |= FLAG_TURNING
            flags |= a["in_range"] << IN_RANGE_SHIFT
            row.append(round(a["x"], 2))
            row.append(round(a["y"], 2))
            row.append(round(a["deg"], 1))
            row.append(flags)
        rows.append(row)

    # Phase edges come off the Demo, not off the rows. The alarm is not
    # recoverable from a phase code: the button only ARMS the robbers, and each
    # then waits for its own gap in traffic before it actually moves.
    summary["press_s"] = summary["t_pursuit"]
    summary["alarm_s"] = summary["t_alarm"]
    return rows, summary


def scan(n_seeds, seed0):
    """Run demos without recording, and keep the statistics that pick scenarios.

    TWO SEED FAMILIES, half each: seed0.. and 0.. The two disagree -- 100.0% both
    caught over one and 98.5% over the other -- and a headline number drawn from
    whichever family this file happened to use is a number chosen by the export
    script. Scanning both and quoting the union is the same amount of work and
    cannot be accused of that.
    """
    out = []
    half = max(1, n_seeds // 2)
    for i in range(half):
        r = Demo(seed=seed0 + i).run()
        r["seed"] = seed0 + i
        out.append(r)
    for i in range(n_seeds - half):
        r = Demo(seed=i).run()
        r["seed"] = i
        out.append(r)
    return out


def choose(stats):
    """Pick the three runs to export. See the module docstring for the criteria."""
    both = [r for r in stats if r["both"]]
    if not both:
        return [(stats[0]["seed"], "reference", "The current rules on a fresh run.")]

    ordered = sorted(both, key=lambda r: r["t_second"])
    median = ordered[len(ordered) // 2]

    gapped = sorted(both, key=lambda r: r["t_second"] - r["t_first"], reverse=True)
    longest = gapped[0]

    rerouted = [r for r in both if r["uturns"] > 0]
    rerouted.sort(key=lambda r: r["uturns"], reverse=True)
    # `rerouted` is walked below rather than indexed, because the most-blocked run is
    # very often ALSO the longest chase -- being stuck is what makes a chase long -- and
    # taking [0] blindly silently dropped the third scenario entirely.

    picks = []
    picks.append((median["seed"], "Reference run",
                  "The median outcome of the scan: both robbers taken, in the time "
                  "the measured distribution says is typical. Nothing special happens, "
                  "which is the point."))
    if longest["seed"] != median["seed"]:
        picks.append((longest["seed"], "The long chase",
                      "The widest gap between the two captures in the scan -- %.0f s "
                      "of the second robber running loose after the first is taken. "
                      "This is the run to watch for the interception: cop 2 aims %.0f in "
                      "up the road ahead of the robber, which is what turns a stern "
                      "chase it can never win into a head-on meeting."
                      % (longest["t_second"] - longest["t_first"], rules.COP_2_LEAD_IN)))
    # A run where the robbers actually had to wait. In most episodes the cops
    # rejoin the loop already heading away and the getaway is immediate, so
    # without picking for it the breakout rule never appears on screen at all --
    # and a mechanism the player cannot show is one a viewer has to take on
    # trust. Waiting time is (alarm - dispatch): released, but not yet moving.
    taken = [p[0] for p in picks]
    waited = [r for r in both
              if r["t_alarm"] is not None and r["t_pursuit"] is not None
              and r["t_alarm"] - r["t_pursuit"] > 1.0 and r["seed"] not in taken]
    waited.sort(key=lambda r: r["t_alarm"] - r["t_pursuit"], reverse=True)
    if waited:
        w = waited[0]
        picks.append((w["seed"], "Held at the bank",
                      "The button armed the robbers with a patrol car near the bank, so "
                      "they stayed put: %.0f s between the press and either of them "
                      "moving. They go when one way out of the bank has %.0f in of "
                      "USABLE road -- half the distance to an oncoming car, the full "
                      "distance to one driving away. Watch the gold band on the "
                      "timeline."
                      % (w["t_alarm"] - w["t_pursuit"], config.BREAKOUT_CLEAR_IN)))
        taken.append(w["seed"])

    for r in rerouted:
        if r["seed"] in taken:
            continue
        picks.append((r["seed"], "Blocked lane",
                      "A run where somebody actually got stuck: %d U-turn(s). A caught "
                      "robber stays on the track as an obstacle, and a single-lane "
                      "line-follow course has no way past it -- so after %.0f s of no "
                      "progress the robot turns round, bars that road for %.0f s and "
                      "re-plans. Without the bar it just drives back into the same jam."
                      % (r["uturns"], config.BLOCKED_UTURN_S, config.REROUTE_HOLD_S)))
        break
    return picks


def main():
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--scan", type=int, default=60,
                   help="demos to run when picking which scenarios to export")
    p.add_argument("--seed", type=int, default=config.SEED)
    p.add_argument("--out", default=os.path.join(PLOT_DIR, "player_data.json"))
    p.add_argument("--html", default=os.path.join(PLOT_DIR, "player.html"),
                   help="standalone page to write; '' to write only the JSON")
    args = p.parse_args()

    print("Pursuit City -- exporting player data")
    print("  scanning %d demos: %d from seed %d, %d from seed 0 -- two independent"
          % (args.scan, args.scan // 2, args.seed, args.scan - args.scan // 2))
    print("  seed families, because on their own they disagree by a point and a half")
    stats = scan(args.scan, args.seed)
    both = [r for r in stats if r["both"]]
    seconds = sorted(r["t_second"] for r in both)
    print("    both caught  %.1f%% (%d/%d)"
          % (100.0 * len(both) / len(stats), len(both), len(stats)))

    scenarios = []
    for seed, name, blurb in choose(stats):
        rows, summary = encode(seed)
        print("    %-14s seed %-6d %d frames, %.1f s, captures at %s"
              % (name, seed, len(rows), summary["duration"],
                 ", ".join("%.1f s" % t for _, t in summary["captures"]) or "none"))
        scenarios.append({
            "name": name, "blurb": blurb, "seed": seed,
            "rows": rows,
            "caught": summary["caught"],
            "press_s": summary["press_s"],
            "alarm_s": summary["alarm_s"],
            "pivots": summary["pivots"],
            "pivot_s": summary["pivot_s"],
            "duration": round(summary["duration"], 2),
            "captures": [[int(i), round(t, 2)] for i, t in summary["captures"]],
        })

    data = {
        "geometry": geometry(),
        "scenarios": scenarios,
        "cops": list(COPS),
        "robbers": list(ROBBERS),
        "n_agents": N_AGENTS,
        "phase_patrol": rules.PHASE_PATROL,
        "phase_pursuit": rules.PHASE_PURSUIT,
        "phase_done": rules.PHASE_DONE,
        "tau": config.TAU,
        "timeline": {
            "nominal_lap_s": round(config.NOMINAL_LAP_S, 2),
            "press_after_s": config.PRESS_AFTER_S,
            "press_jitter_s": config.PRESS_JITTER_S,
            "breakout_clear_in": config.BREAKOUT_CLEAR_IN,
            "breakout_streak": config.BREAKOUT_STREAK,
            "breakout_patience_s": config.BREAKOUT_PATIENCE_S,
            "corpse_clear_in": config.CORPSE_CLEAR_IN,
            "episode_max_s": config.EPISODE_MAX_S,
        },
        "turning": {
            "pivot_rate_dps": config.PIVOT_RATE_DPS,
            "turn_90_ms": config.TURN_90_MS,
            "uturn_ms": config.UTURN_PIVOT_MS,
            "settle_ms": config.JUNCTION_BRAKE_MS,
            "bank_exit_ms": config.BANK_EXIT_MS,
            "a_max": config.A_MAX,
        },
        "stop_sign": {
            "sign_approaches": list(config.SIGN_APPROACHES),
            "line_in": config.STOP_LINE_IN,
            "slow_in": config.STOP_SLOW_IN,
            "vis_in": config.SIGN_VIS_IN,
            "hold_s": config.STOP_HOLD_S,
            "clear_in": config.STOP_CLEAR_IN,
            "wait_tok_ms": config.WAIT_TOK_MS,
        },
        "gap": {
            "slow_in": config.GAP_SLOW_IN,
            "hold_in": config.GAP_HOLD_IN,
        },
        "rule": {
            "capture_radius_in": config.CAPTURE_RADIUS_IN,
            "capture_hold_s": config.CAPTURE_HOLD_S,
            # What the simulator actually waited. The base station holds a millisecond
            # timer, the sim holds whole decisions, and the decision count is rounded UP
            # so the rehearsal can never be more permissive than the hardware.
            "capture_hold_enforced_s": round(config.CAPTURE_HOLD_DECISIONS * config.TAU, 2),
            "cops_required": config.COPS_REQUIRED_FOR_CAPTURE,
            "cop_2_lead_in": rules.COP_2_LEAD_IN,
            "cop_bunch_in": config.COP_BUNCH_IN,
            "decision_hz": config.DECISION_HZ,
            "speeds": list(config.SPEEDS),
        },
        "population": {
            "episodes": len(stats),
            "both_pct": round(100.0 * len(both) / len(stats), 1),
            "median_second_s": round(seconds[len(seconds) // 2], 1) if seconds else None,
            # What a run really spends standing still, turning. Taken over the whole
            # scan and not over the exported episodes: those are picked for being
            # atypical, and the blocked-lane one turns far more than a normal run.
            "pivot_s_median": round(sorted(r["pivot_s"] for r in stats)[len(stats) // 2], 1),
            "pivots_median": sorted(r["pivots"] for r in stats)[len(stats) // 2],
        },
    }

    os.makedirs(os.path.dirname(args.out) or ".", exist_ok=True)
    blob = json.dumps(data, separators=(",", ":"))
    with open(args.out, "w") as fh:
        fh.write(blob)
    print("  wrote %s (%.0f KB)" % (args.out, os.path.getsize(args.out) / 1024.0))

    if args.html:
        with open(TEMPLATE) as fh:
            page = fh.read()
        if page.count(PLACEHOLDER) != 1:
            print("  ERROR: %s must contain exactly one %s" % (TEMPLATE, PLACEHOLDER))
            return 1
        # Only closing script tags can break out of the block; the JSON contains no
        # other HTML-significant text, so this is the whole escape.
        page = page.replace(PLACEHOLDER, blob.replace("</", "<\\/"))
        with open(args.html, "w") as fh:
            fh.write(page)
        print("  wrote %s (%.0f KB, self-contained)"
              % (args.html, os.path.getsize(args.html) / 1024.0))
    return 0


if __name__ == "__main__":
    sys.exit(main())
