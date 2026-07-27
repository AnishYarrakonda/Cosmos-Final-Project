"""Score robot/rules.py over many randomised demos, and report honestly.

This is the number that gets quoted, so it is worth being precise about what it
means: every decision in every run came out of robot/rules.py, which is the
literal file pasted into MakeCode. There is no separate "simulation policy".

Two halves are scored, because the demo has two halves. PATROL: sign
compliance, the four-way-stop meet, right-of-way discipline, and cop-to-cop
gap keeping. PURSUIT: the breakout gate (how much clearance the robbers
actually got, and whether patience had to fire) and the captures.

What it still does NOT include: line-following error, wheel slip, and radio
packet loss. Those are the reasons the mat will not reproduce this exactly, and
the honest way to say so is to say so, rather than to invent noise magnitudes
that would make the output look more rigorous than the evidence behind it.

    python3 -m sim.measure                 # config.EPISODES runs
    python3 -m sim.measure --episodes 1000
    python3 -m sim.measure --csv out.csv
"""

import argparse
import os
import sys

_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if __package__ in (None, ""):
    sys.path.insert(0, _ROOT)
sys.path.insert(0, os.path.join(_ROOT, "robot"))

import rules                                # noqa: E402
from sim import config                      # noqa: E402
from sim.env import Demo, COPS, ROBBERS     # noqa: E402

#: "Both cops at the hub at once" for the four-way-meet count. Wider than the
#: node box on purpose: the meet includes the approach, and the box alone
#: misses a pair that queues just outside it.
_MEET_IN = 12.0
#: Directed edge / frac that IS the hub, for geodesic distance to it.
_HUB_DE = None
for _de in range(rules.N_DIRECTED):
    if rules.DE_HEAD[_de] == rules.NODE_HUB:
        _HUB_DE = _de
        break


def percentile(values, q):
    if not values:
        return 0.0
    s = sorted(values)
    k = min(len(s) - 1, max(0, int(round(q * (len(s) - 1)))))
    return s[k]


def _boxes(de, frac):
    """The signed junctions whose box this robot currently occupies."""
    out = []
    for node in (rules.DE_TAIL[de], rules.DE_HEAD[de]):
        if rules.SIGN_AT_NODE[node] == 1 and rules.in_node_box(node, de, frac) == 1:
            out.append(node)
    return out


def run_one(seed):
    """One demo, stepped by hand so the patrol can be scored as it happens."""
    d = Demo(seed=seed)
    signed_crossings = 0
    unserved_crossings = 0
    prev_lockout = list(d.sign_lockout_until)
    last_served = [None for _ in COPS]
    prev_de = list(d.de)
    meet = False
    row_violation_frames = 0
    min_gap = None
    breakout_cop_in = None

    while not d.done():
        d.step()
        if d.phase == rules.PHASE_PATROL:
            for c in COPS:
                # The lockout only ever ARMS when the mandatory hold completed
                # and right-of-way said go, so a lockout change is a served
                # stop. Remembered with its own clock rather than read off the
                # running lockout: a long right-of-way queue plus the exit
                # pivot can outlast the lockout itself, and that is a stop
                # served slowly, not a sign run.
                if d.sign_lockout_until[c] != prev_lockout[c]:
                    prev_lockout[c] = d.sign_lockout_until[c]
                    last_served[c] = d.decision
                # A signed junction was crossed when the road changes and the
                # old road ended at a signed node. UNSERVED if no stop was
                # served in the seconds it took to arrive from one.
                if d.de[c] != prev_de[c]:
                    if rules.SIGN_AT_NODE[rules.DE_HEAD[prev_de[c]]] == 1:
                        signed_crossings += 1
                        recently = (last_served[c] is not None
                                    and d.decision - last_served[c]
                                    <= int(6.0 * config.DECISION_HZ))
                        if not recently:
                            unserved_crossings += 1
                    prev_de[c] = d.de[c]
            c1, c2 = COPS
            gap = d._body_gap(c1, c2)
            if min_gap is None or gap < min_gap:
                min_gap = gap
            near = 0
            for c in COPS:
                if rules.geodesic(d.de[c], d.frac(c), _HUB_DE, 1.0) <= _MEET_IN:
                    near += 1
            if near == len(COPS):
                meet = True
            # Two cops MOVING inside the same signed junction's box, CLOSE, is a
            # right-of-way failure. One moving past one waiting is the rule
            # working (stopped robots do not count), and two in the box at a
            # safe distance -- one braking for its line while the other exits
            # the far side -- is concurrency, not conflict. The failure being
            # hunted is a near-miss in the crossing itself.
            if d.v[c1] > config.BLOCKED_SPEED_IN_S and d.v[c2] > config.BLOCKED_SPEED_IN_S:
                if gap < config.STOP_CLEAR_IN:
                    b1 = _boxes(d.de[c1], d.frac(c1))
                    b2 = _boxes(d.de[c2], d.frac(c2))
                    if any(n in b2 for n in b1):
                        row_violation_frames += 1
        else:
            for c in COPS:
                prev_de[c] = d.de[c]
        # Clearance the robbers actually got, sampled at the breakout instant.
        if breakout_cop_in is None and d.t_alarm is not None:
            w_de, w_frac, w_ok, w_dead = d.world()
            best = None
            for c in COPS:
                if not w_ok[c]:
                    continue
                g = rules.geodesic(w_de[c], w_frac[c], rules.BANK_DE, rules.BANK_FRAC)
                if best is None or g < best:
                    best = g
            breakout_cop_in = best

    r = {
        "caught": len([x for x in ROBBERS if not d.active[x]]),
        "both": all(not d.active[x] for x in ROBBERS),
        "t_end": d.t,
        "t_first": d.captures[0][1] if d.captures else None,
        "t_second": d.captures[1][1] if len(d.captures) > 1 else None,
        "uturns": sum(d.uturns),
        "t_pursuit": d.t_pursuit,
        "t_alarm": d.t_alarm,
        "pivots": sum(d.pivots),
        "pivot_s": sum(d.pivot_s),
        "seed": seed,
        "signed_crossings": signed_crossings,
        "unserved_crossings": unserved_crossings,
        "hub_meet": meet,
        "row_violation_frames": row_violation_frames,
        "min_patrol_gap": min_gap,
        "breakout_cop_in": breakout_cop_in,
    }
    if r["t_alarm"] is not None and r["t_pursuit"] is not None:
        r["arm_to_leave"] = r["t_alarm"] - r["t_pursuit"]
        r["patience_fired"] = r["arm_to_leave"] >= config.BREAKOUT_PATIENCE_S - 0.3
    else:
        r["arm_to_leave"] = None
        r["patience_fired"] = False
    return r


def run(episodes, seed0):
    return [run_one(seed0 + i) for i in range(episodes)]


def main():
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--episodes", type=int, default=config.EPISODES)
    p.add_argument("--seed", type=int, default=config.SEED)
    p.add_argument("--csv", default=None)
    args = p.parse_args()

    print("Pursuit City -- measuring robot/rules.py")
    print("  config     %s" % config.CONFIG_PATH)
    print("  rule set   both cops within %.0f in, held %.1f s"
          % (rules.CAPTURE_RADIUS_IN, config.CAPTURE_HOLD_S))
    print("  timeline   patrol (laps + hub circuits, signs obeyed) until the sim")
    print("             presses at %.0f+/-%.0f s; robbers self-release; %.0f s ceiling"
          % (config.PRESS_AFTER_S, config.PRESS_JITTER_S, config.EPISODE_MAX_S))
    print("  turns      settle %d ms + %.0f deg/s pivot, charged on every crossing"
          % (config.JUNCTION_BRAKE_MS, config.PIVOT_RATE_DPS))
    print("  runs       %d (seeds %d..%d), cop and robber placement jittered each run\n"
          % (args.episodes, args.seed, args.seed + args.episodes - 1))

    rows = run(args.episodes, args.seed)
    n = len(rows)
    both = [r for r in rows if r["both"]]
    some = [r for r in rows if r["caught"] >= 1]
    firsts = [r["t_first"] for r in both]
    seconds = [r["t_second"] for r in both]
    gaps = [r["t_second"] - r["t_first"] for r in both]

    print("  PATROL  (the graded traffic behaviour)")
    crossings = sum(r["signed_crossings"] for r in rows)
    unserved = sum(r["unserved_crossings"] for r in rows)
    meets = len([r for r in rows if r["hub_meet"]])
    viol = sum(r["row_violation_frames"] for r in rows)
    min_gaps = [r["min_patrol_gap"] for r in rows if r["min_patrol_gap"] is not None]
    print("    stop-sign compliance    %d of %d signed crossings ran the sign (%.1f%% obeyed)"
          % (unserved, crossings,
             100.0 * (crossings - unserved) / max(1, crossings)))
    print("    four-way-stop meet      %d/%d runs had both cops at the hub together"
          % (meets, n))
    print("    right-of-way            %d frames of two cops moving in one junction"
          % viol)
    print("                            (across all %d runs; the target is 0)" % n)
    print("    closest cop-to-cop      p10 %.1f in   worst %.1f in   (bodies touch at %.1f)"
          % (percentile(min_gaps, 0.1), min(min_gaps), config.COLLISION_DIST))
    print()

    print("  BREAKOUT  (the gate that replaced the instant launch)")
    clearances = [r["breakout_cop_in"] for r in rows if r["breakout_cop_in"] is not None]
    waits = [r["arm_to_leave"] for r in rows if r["arm_to_leave"] is not None]
    patience = len([r for r in rows if r["patience_fired"]])
    if clearances:
        print("    cop distance at commit  median %.1f in   worst %.1f in  (raw, not usable:"
              % (percentile(clearances, 0.5), min(clearances)))
        print("                            a cop right at the bank DRIVING AWAY is a legal")
        print("                            go, and the kerb-hold covers the physical join."
              "\n                            The failure this replaces launched at ~9 in ONCOMING.)")
    if waits:
        print("    armed -> leaving        median %.1f s   p90 %.1f s   patience fired %d/%d"
              % (percentile(waits, 0.5), percentile(waits, 0.9), patience, n))
    print()

    print("  PURSUIT")
    print("    at least one caught     %6.1f%%   (%d/%d)"
          % (100.0 * len(some) / n, len(some), n))
    print("    BOTH caught             %6.1f%%   (%d/%d)"
          % (100.0 * len(both) / n, len(both), n))
    if both:
        print("    first capture     median %5.1f s   p90 %5.1f s   worst %5.1f s"
              % (percentile(firsts, 0.5), percentile(firsts, 0.9), max(firsts)))
        print("    second capture    median %5.1f s   p90 %5.1f s   worst %5.1f s"
              % (percentile(seconds, 0.5), percentile(seconds, 0.9), max(seconds)))
        print("    gap between them  median %5.1f s   (a visibly sequential chase "
              "needs this above ~3 s)" % percentile(gaps, 0.5))
        print()
        pivots = [r["pivots"] for r in rows]
        pivot_s = [r["pivot_s"] for r in rows]
        print("    the demo therefore runs about %.0f s end to end."
              % percentile(seconds, 0.9))
        print("    turning cost      %.0f pivots per run, %.1f s of the run standing"
              % (percentile(pivots, 0.5), percentile(pivot_s, 0.5)))
        print("                      still swinging the nose round. Nominal lap %.1f s,"
              % config.NOMINAL_LAP_S)
        print("                      of which %.1f s is the four crossings."
              % (config.NOMINAL_LAP_S - config.OUTER_PERIMETER / config.V_CRUISE))
    failures = [r for r in rows if not r["both"]]
    if failures:
        print()
        print("    %d run(s) did NOT take both robbers. Seeds: %s"
              % (len(failures), ", ".join(str(r["seed"]) for r in failures[:12])))

    if args.csv:
        os.makedirs(os.path.dirname(args.csv) or ".", exist_ok=True)
        with open(args.csv, "w") as fh:
            fh.write("seed,caught,both,t_first,t_second,t_end,uturns,"
                     "unserved_crossings,signed_crossings,hub_meet,row_violation_frames,"
                     "min_patrol_gap,breakout_cop_in,arm_to_leave,patience_fired\n")
            for r in rows:
                fh.write("%d,%d,%d,%s,%s,%.2f,%d,%d,%d,%d,%d,%s,%s,%s,%d\n"
                         % (r["seed"], r["caught"], 1 if r["both"] else 0,
                            "" if r["t_first"] is None else "%.2f" % r["t_first"],
                            "" if r["t_second"] is None else "%.2f" % r["t_second"],
                            r["t_end"], r["uturns"],
                            r["unserved_crossings"], r["signed_crossings"],
                            1 if r["hub_meet"] else 0, r["row_violation_frames"],
                            "" if r["min_patrol_gap"] is None else "%.2f" % r["min_patrol_gap"],
                            "" if r["breakout_cop_in"] is None else "%.2f" % r["breakout_cop_in"],
                            "" if r["arm_to_leave"] is None else "%.2f" % r["arm_to_leave"],
                            1 if r["patience_fired"] else 0))
        print("\n  wrote %s" % args.csv)

    print("\n  NOT modelled: line-following error, wheel slip, radio packet loss,")
    print("  or the camera (signs are detected by geometry -- an assumed ideal detector).")
    print("  Calibrate SPEED_PCT, LINE_TAPE_VALUE and PIVOT_RATE_DPS before trusting\n  this on the mat -- see the bring-up order in docs/bringup.md.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
