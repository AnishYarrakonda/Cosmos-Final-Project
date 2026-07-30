"""Bake the scripted-demo timeline into robot/script.py.

    python3 -m sim.gen_script            -> writes robot/script.py
    python3 -m sim.gen_script --check    -> exit 1 if it is stale

WHY THIS EXISTS
---------------
Same reason sim/gen_rules.py exists: MakeCode has no imports, so robot/script.py
cannot read config/mat_config.json. The numbers have to be flat literals in the
file that gets pasted into the editor. Hand-typing them would put a transcription
step between the tape measure and the robot, and that step is exactly where a
demo dies.

So: EDIT THE CONFIG, RERUN THIS. Never edit robot/script.py.

WHAT IT EMITS
-------------
Five parallel flat lists plus two index tables, in the dialect robot/build.py
enforces -- no tuples, no dicts, no comprehensions, no list repetition, no
module-level empty lists, every parameter annotated.

    STEP_KIND[i]  0 HOLD  1 FOLLOW  2 PIVOT  3 CREEP  4 DONE
    STEP_MS[i]    duration of step i
    STEP_ARG[i]   FOLLOW/CREEP -> motor percent;  PIVOT -> +1 right, -1 left
    ROLE_FIRST[r] index of role r's first step
    ROLE_COUNT[r] how many steps role r has

Roles: 0 COP1, 1 COP2, 2 ROB1, 3 ROB2.

DURATIONS ARE DISTANCE / SPEED, never hand-typed. The speeds are the calibrated
ones (100 cm of tape timed at three motor percents, 2026-07-30); the distances
are the taped mat. If either changes, every duration here changes with it.
"""

import argparse
import json
import os
import sys

if __package__ in (None, ""):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
CONFIG_PATH = os.path.join(ROOT, "config", "mat_config.json")
OUT_PATH = os.path.join(ROOT, "robot", "script.py")

KIND_HOLD = 0
KIND_FOLLOW = 1
KIND_PIVOT = 2
KIND_CREEP = 3
KIND_DONE = 4

PIVOT_RIGHT = 1
PIVOT_LEFT = -1


def _cfg():
    with open(CONFIG_PATH) as fh:
        return json.load(fh)["scripted_demo"]


def _full_cfg():
    """The whole config. render() needs robot_tuning and radio as well, because
    the scripted program does not carry rules.py and so has nowhere else to get
    the hardware constants hal.py names."""
    with open(CONFIG_PATH) as fh:
        return json.load(fh)


def _ms(distance_cm, speed_cm_s):
    """Duration of a leg. The ONLY way a duration is ever produced here."""
    if speed_cm_s <= 0.0:
        raise ValueError("cannot drive %.3f cm at %.3f cm/s" % (distance_cm, speed_cm_s))
    return int(round(1000.0 * distance_cm / speed_cm_s))


class Steps(object):
    """Accumulates (kind, ms, arg) triples and remembers what each one was for.

    The labels never reach the robot. They exist so the gate can say WHICH leg
    is wrong rather than just that the total is off, and so a mat run can be cut
    short at a named step.
    """

    def __init__(self):
        self.kind = []
        self.ms = []
        self.arg = []
        self.label = []

    def add(self, kind, ms, arg, label):
        # A zero-length step is worse than a missing one: step_at() can never
        # return it, so it is invisible to the robot and to every gate that
        # walks the timeline, while still sitting in the table looking like a
        # leg that happens. It is always a squeezed-out budget -- "run to trap 1"
        # coming out as 0 ms because the patrol legs already used the clock --
        # and it must be a hard error, not a max(x, 0).
        if ms <= 0:
            raise ValueError(
                "%s has no duration (%d ms). Something upstream used the clock "
                "this leg needed; fix the timeline, do not clamp it." % (label, ms))
        self.kind.append(kind)
        self.ms.append(int(ms))
        self.arg.append(int(arg))
        self.label.append(label)

    def truncate_at(self, t_ms, label_suffix):
        """Break off at the first STEP BOUNDARY at or after t_ms.

        Used to end the patrol mid-circuit when the robbers move. Cutting a step
        in half instead would leave a car part-way through a pivot or half way
        along a straight and then start the next leg as if it were somewhere
        else, so the cop finishes whatever it is doing and breaks off from a
        place the script can name.
        """
        acc = 0
        for i in range(len(self.ms)):
            acc = acc + self.ms[i]
            if acc >= t_ms:
                del self.kind[i + 1:]
                del self.ms[i + 1:]
                del self.arg[i + 1:]
                del self.label[i + 1:]
                self.label[i] = self.label[i] + label_suffix
                return acc
        raise ValueError(
            "cannot break off at %d ms: the patrol is only %d ms long. Raise "
            "CIRCUITS_BEFORE_BREAKOUT." % (t_ms, acc))

    def total(self):
        return sum(self.ms)

    def pivot(self, tn, swing_ms, sign, label):
        """A pivot, with the settle that has to come before it.

        Starting a pivot against the momentum of the leg that just ended puts
        the sensor bar somewhere other than over the junction when the wheels
        begin to counter-rotate -- drive.pivot_in_place says the same thing and
        settles for the same reason. The settle is emitted as its own HOLD step
        rather than carved out of the swing, because the swing duration IS the
        yaw-rate arithmetic: shortening it to 780 ms would turn 78 degrees and
        quietly leave the robot off the road.

        Skipped when the robot is already stopped -- a settle after a HOLD
        settles nothing and only spends clock.
        """
        if len(self.kind) > 0 and self.kind[-1] != KIND_HOLD:
            self.add(KIND_HOLD, tn["JUNCTION_BRAKE_MS"], 0, label + " (settle)")
        self.add(KIND_PIVOT, swing_ms, sign, label)


def _derived(sd):
    """Everything the timeline is built out of, computed once, from the config."""
    g = sd["geometry"]
    d = {}
    d["long_half"] = (g["OUTER_W"] - 2.0 * g["CORNER_R"]) / 2.0
    d["short_half"] = (g["OUTER_H"] - 2.0 * g["CORNER_R"]) / 2.0
    d["quarter_lap"] = d["long_half"] + g["CORNER_ARC"] + d["short_half"]
    d["perimeter"] = 4.0 * d["quarter_lap"]
    return d


def _cop_circuit(sd, der, hub_yield_ms, sync_ms):
    """One patrol circuit for one cop: N -> E -> C -> N.

    Cop 2 runs the exact 180-degree mirror (S -> W -> C -> S) and every leg is
    the same length, so both cops share this function and differ only in
    hub_yield_ms -- which is the whole point of the four-way stop.
    """
    g = sd["geometry"]
    sp = sd["speeds"]
    tn = sd["turning"]
    sg = sd["signs"]

    slow = sp["V_SLOW"]
    cruise = sp["V_CRUISE"]
    p_slow = sp["PCT_SLOW"]
    p_cruise = sp["PCT_CRUISE"]

    s = Steps()

    # --- the long straight out of N, with the green sign partway along it -----
    # Split so the speed CHANGE is visible. A car that simply starts slow does
    # not read as a car obeying a sign.
    runup = sd["timeline"]["CRUISE_RUNUP_CM"]
    s.add(KIND_FOLLOW, _ms(runup, cruise), p_cruise, "A1 runup cruise")
    s.add(KIND_FOLLOW, _ms(sg["SLOW_ZONE_CM"], slow), p_slow, "A2 green zone slow")

    # --- round the corner, then down the short side to the red sign ----------
    s.add(KIND_FOLLOW, _ms(g["CORNER_ARC"], cruise), p_cruise, "A3 corner arc")

    # The straight run south before the fillet starts, minus the stop-line
    # setback. CORNER_R is subtracted because the cop comes OFF the corner arc
    # at OUTER_H/2 - CORNER_R and the E fillet leaves the rail again at
    # +CORNER_R, so the straight between them is short_half - CORNER_R, not
    # short_half. Without that term CORNER_R is spent twice -- once here and
    # once inside FILLET_ARC below -- and A4+A6 covers 36.2 cm of a 26.2 cm
    # route. Measured in the sim: every cop overran the hub by exactly 10.0 cm
    # on every lap, and at the four-way meet the two cars closed to 0.3 cm,
    # which is not a meet, it is a collision nothing was modelling.
    approach = der["short_half"] - g["CORNER_R"] - sg["STOP_LINE_CM"]
    s.add(KIND_FOLLOW, _ms(approach, cruise), p_cruise, "A4 approach stop line")
    s.add(KIND_HOLD, sg["STOP_HOLD_MS"], 0, "A5 red sign hold")

    # --- into the intersection: E is FILLETED, so this is a curve, not a pivot
    fillet = sg["STOP_LINE_CM"] + g["FILLET_ARC"]
    s.add(KIND_FOLLOW, _ms(fillet, slow), p_slow, "A6 fillet curve into spoke")
    s.add(KIND_FOLLOW, _ms(g["SPOKE_EC_STRAIGHT"], slow), p_slow, "A7 spoke to hub")

    # --- the hub: a SQUARE four-way, so this one really is a pivot -----------
    s.add(KIND_HOLD, sd["timeline"]["HUB_SETTLE_MS"], 0, "A8 hub settle")
    s.add(KIND_HOLD, hub_yield_ms, 0, "A9 hub yield")
    s.add(KIND_CREEP, _ms(tn["CREEP_CM"], slow), p_slow, "A10a creep axis onto hub")
    s.pivot(tn, tn["TURN_90_MS"], PIVOT_RIGHT, "A10b pivot right out of hub")

    # --- back out to the rim and round to the start ---------------------------
    s.add(KIND_FOLLOW, _ms(g["SPOKE_NC"], slow), p_slow, "A11 spoke out to rim")
    s.add(KIND_CREEP, _ms(tn["CREEP_CM"], slow), p_slow, "A12a creep axis onto rim")
    s.pivot(tn, tn["TURN_90_MS"], PIVOT_RIGHT, "A12b pivot right onto rim")

    if sync_ms > 0:
        s.add(KIND_HOLD, sync_ms, 0, "A13 sync hold")
    return s


def _cop_role(sd, der, role):
    """A cop's whole timeline: N circuits, then the pursuit."""
    tl = sd["timeline"]
    sp = sd["speeds"]
    tn = sd["turning"]

    yield_ms = tl["HUB_YIELD_COP1_MS"] if role == 0 else tl["HUB_YIELD_COP2_MS"]

    # The circuit is a FIXED PERIOD. Cop 2 waits longer at the hub, so Cop 1
    # absorbs the difference in a sync hold. Without this the two drift apart by
    # the yield difference every lap and stop meeting at the hub -- which is the
    # entire M5 milestone.
    bare = _cop_circuit(sd, der, yield_ms, 0).total()
    sync = tl["CIRCUIT_MS"] - bare
    if sync < 0:
        raise ValueError(
            "CIRCUIT_MS (%d) is shorter than cop %d's circuit (%d ms). "
            "Raise CIRCUIT_MS or cut a hold." % (tl["CIRCUIT_MS"], role + 1, bare))

    s = Steps()
    n = tl["CIRCUITS_BEFORE_BREAKOUT"]
    for lap in range(n):
        leg = _cop_circuit(sd, der, yield_ms, sync)
        for i in range(len(leg.kind)):
            s.add(leg.kind[i], leg.ms[i], leg.arg[i],
                  "L%d %s" % (lap + 1, leg.label[i]))

    # --- pursuit --------------------------------------------------------------
    # The cops keep patrolling for COP_REACT_MS after the robbers move, then
    # ABANDON THE CIRCUIT WHERE THEY STAND. The laps above are laid down as
    # whole circuits and then cut, rather than the pursuit being bolted onto the
    # end of the last one -- otherwise CIRCUITS_BEFORE_BREAKOUT silently
    # overrides COP_REACT_MS, the cops patrol on obliviously for the twelve
    # seconds it takes to finish the lap, and the run to trap 1 has no clock
    # left to happen in. (It came out at 0 ms, which is a cop declaring a
    # capture from wherever it happened to be standing.)
    #
    # The legs below are COARSE ON PURPOSE: they are the part that gets refined
    # against the mat at build steps 8 and 9, and every one of them is a plain
    # "drive fast this way for this long" that the line follower steers.
    p_fast = sp["PCT_FAST"]
    breakoff = tl["BREAKOUT_MS"] + tl["COP_REACT_MS"]
    s.truncate_at(breakoff, " [BREAK OFF]")

    if role == 0:
        # Cop 1 turns LEFT at the rim -- against the patrol direction -- to meet
        # ROB 1 head-on at the top-left. Signs are waived; this is the siren.
        s.add(KIND_CREEP, _ms(tn["CREEP_CM"], sp["V_FAST"]), p_fast, "P1 creep to rim")
        s.pivot(tn, tn["TURN_90_MS"], PIVOT_LEFT, "P1 pivot LEFT, against patrol")
        s.add(KIND_FOLLOW, tl["TRAP1_MS"] - s.total(), p_fast, "P2 run down to trap 1")
        s.add(KIND_HOLD, 1500, 0, "P3 hold trap 1")
        # Cut through the hub to the far corner for trap 2.
        s.pivot(tn, tn["UTURN_MS"], PIVOT_RIGHT, "P4 u-turn toward the hub")
        s.add(KIND_FOLLOW, tl["TRAP2_MS"] - s.total(), p_fast, "P5 cut through hub to trap 2")
    else:
        # Cop 2 stays with the patrol direction and closes from behind.
        s.add(KIND_FOLLOW, tl["TRAP1_MS"] - s.total(), p_fast, "P2 close from behind to trap 1")
        s.add(KIND_HOLD, 1500, 0, "P3 hold trap 1")
        s.add(KIND_FOLLOW, tl["TRAP2_MS"] - s.total(), p_fast, "P5 follow the rim to trap 2")

    s.add(KIND_HOLD, tl["TOTAL_MS"] - s.total(), 0, "P6 hold trap 2")
    return s


def _robber_role(sd, role):
    """A robber: parked, then out of the bank, then flat out until caught."""
    tl = sd["timeline"]
    sp = sd["speeds"]
    tn = sd["turning"]
    bk = sd["bank"]

    is_rob1 = (role == 2)
    s = Steps()

    # Parked on the bank, motors off, for most of the show.
    s.add(KIND_HOLD, tl["BREAKOUT_MS"], 0, "B0 parked in the bank")

    # Straight south off the building. The trigger is the SENSOR BAR reaching
    # the line (BAR_TRIGGER_RUN), not the wheel axis reaching it -- the bar
    # leads the axis by robot.BAR_AHEAD_OF_AXIS.
    s.add(KIND_CREEP, _ms(bk["BAR_TRIGGER_RUN"], sp["V_SLOW"]), sp["PCT_SLOW"],
          "B1 south off the bank onto the line")

    # ROB 1 turns right and runs the rim clockwise; ROB 2 turns left and runs it
    # counter-clockwise. Opposite directions -- that is the split, and it is why
    # one capture does not hand the cops the other robber standing beside it.
    turn = bk["ROB1_EXIT_PIVOT"] if is_rob1 else bk["ROB2_EXIT_PIVOT"]
    s.pivot(tn, tl["ROBBER_PIVOT_MS"], turn,
            "B2 pivot %s out of the bank" % ("right/west" if is_rob1 else "left/east"))

    caught_at = tl["TRAP1_MS"] if is_rob1 else tl["TRAP2_MS"]
    s.add(KIND_FOLLOW, caught_at - s.total(), sp["PCT_FAST"], "B3 run")
    s.add(KIND_DONE, tl["TOTAL_MS"] - caught_at, 0, "B4 captured, stay put")
    return s


def build(sd):
    der = _derived(sd)
    roles = []
    roles.append(_cop_role(sd, der, 0))
    roles.append(_cop_role(sd, der, 1))
    roles.append(_robber_role(sd, 2))
    roles.append(_robber_role(sd, 3))
    return roles, der


def _flat(roles):
    kind = []
    ms = []
    arg = []
    first = []
    count = []
    for r in roles:
        first.append(len(kind))
        count.append(len(r.kind))
        kind.extend(r.kind)
        ms.extend(r.ms)
        arg.extend(r.arg)
    return kind, ms, arg, first, count


def _fmt(name, values, per_line):
    out = [name + " = ["]
    row = []
    for i, v in enumerate(values):
        row.append(str(v))
        if len(row) == per_line or i == len(values) - 1:
            out.append("    " + ", ".join(row) + ("," if i != len(values) - 1 else ""))
            row = []
    out.append("]")
    return "\n".join(out)


def render(sd):
    roles, der = build(sd)
    kind, ms, arg, first, count = _flat(roles)
    tl = sd["timeline"]
    cfg = _full_cfg()

    lines = []
    lines.append('"""The hardcoded backup demo, as a table. GENERATED -- DO NOT EDIT.')
    lines.append("")
    lines.append("    python3 -m sim.gen_script")
    lines.append("")
    lines.append("Written by sim/gen_script.py from config/mat_config.json -> scripted_demo.")
    lines.append("Edit the config and rerun; an edit here is overwritten and, worse, makes the")
    lines.append("simulator and the robot disagree about the same demo.")
    lines.append("")
    lines.append("This is the whole choreography. Nothing in it asks where the robot is: line")
    lines.append("following steers, the ultrasonic stops, and this table decides everything")
    lines.append("else off one clock that the base station starts for all four robots at once.")
    lines.append("")
    lines.append("STEP_KIND  0 HOLD (motors off)  1 FOLLOW (line-follow at STEP_ARG percent)")
    lines.append("           2 PIVOT (sensor-terminated, STEP_ARG +1 right / -1 left)")
    lines.append("           3 CREEP (straight, no steering, STEP_ARG percent)")
    lines.append("           4 DONE (captured; hold position)")
    lines.append("")
    lines.append("Roles: 0 COP1, 1 COP2, 2 ROB1, 3 ROB2.")
    lines.append('"""')
    lines.append("")
    lines.append("# === CPYTHON ANNOTATION SHIM -- build.py strips this block ===")
    lines.append("number = float")
    lines.append("List = list")
    lines.append("# === END CPYTHON ANNOTATION SHIM ===")
    lines.append("")
    lines.append("# === BEGIN GENERATED TABLES ===")
    lines.append("")
    lines.append("KIND_HOLD = 0")
    lines.append("KIND_FOLLOW = 1")
    lines.append("KIND_PIVOT = 2")
    lines.append("KIND_CREEP = 3")
    lines.append("KIND_DONE = 4")
    lines.append("")
    lines.append("ROLE_COP1 = 0")
    lines.append("ROLE_COP2 = 1")
    lines.append("ROLE_ROB1 = 2")
    lines.append("ROLE_ROB2 = 3")
    lines.append("N_ROLES = 4")
    lines.append("")
    lines.append("TOTAL_MS = %d" % tl["TOTAL_MS"])
    lines.append("CIRCUIT_MS = %d" % tl["CIRCUIT_MS"])
    lines.append("BREAKOUT_MS = %d" % tl["BREAKOUT_MS"])
    lines.append("CAPTURE_RADIUS_CM = %.4f" % tl["CAPTURE_RADIUS_CM"])
    lines.append("PIVOT_PCT = %d" % sd["turning"]["PIVOT_PCT"])
    lines.append("PIVOT_TIMEOUT_MS = %d" % sd["turning"]["PIVOT_TIMEOUT_MS"])
    lines.append("JUNCTION_BRAKE_MS = %d" % sd["turning"]["JUNCTION_BRAKE_MS"])
    lines.append("PIVOT_CONFIRM_FROM_PCT = %d" % sd["turning"]["PIVOT_CONFIRM_FROM_PCT"])
    lines.append("PIVOT_CONFIRM_SAMPLES = %d" % sd["turning"]["PIVOT_CONFIRM_SAMPLES"])
    lines.append("STOP_AFTER_STATE = %d" % sd["test"]["STOP_AFTER_STATE"])
    lines.append("")

    # Follower tuning. script_main.py's follower is the only consumer.
    fo = sd["follow"]
    lines.append("FOLLOW_MIN_PCT = %d" % fo["MIN_PCT"])
    lines.append("FOLLOW_MAX_PCT = %d" % fo["MAX_PCT"])
    lines.append("FOLLOW_SOFT_NUM = %d" % fo["SOFT_NUM"])
    lines.append("FOLLOW_SOFT_DEN = %d" % fo["SOFT_DEN"])
    lines.append("FOLLOW_SEARCH_PCT = %d" % fo["SEARCH_PCT"])
    lines.append("BLUE_CROSS_MS = %d" % fo["BLUE_CROSS_MS"])
    lines.append("LOOP_MS = %d" % fo["LOOP_MS"])
    lines.append("ESTOP_CM = %.2f" % fo["ESTOP_CM"])
    lines.append("ESTOP_CLEAR_CM = %.2f" % fo["ESTOP_CLEAR_CM"])
    lines.append("ESTOP_POLL_MS = %d" % fo["ESTOP_POLL_MS"])
    lines.append("")

    # Constants hal.py and proto.py reference by name. In the adaptive programs
    # these arrive from rules.py's generated block, which build.py concatenates
    # above hal.py. The scripted program does not carry rules.py -- it has no
    # topology and no policy -- so the same values are restated here, from the
    # same config keys gen_rules.py reads. Two generators, one source; if they
    # ever disagree the config changed under one of them.
    rt = cfg["robot_tuning"]
    lines.append("MOTOR_PWM_MAX = %d" % rt["MOTOR_PWM_MAX"])
    lines.append("MOTOR_PWM_MIN = %d" % rt["MOTOR_PWM_MIN"])
    lines.append("NUM_LINE_SENSORS = %d" % rt["NUM_LINE_SENSORS"])
    lines.append("WHITE_MIN = %d" % rt["WHITE_MIN"])
    lines.append("RED_LEARNED_ID = %d" % rt["RED_LEARNED_ID"])
    lines.append("RADIO_GROUP = %d" % cfg["radio"]["RADIO_GROUP"])
    lines.append("")
    lines.append("ID_COP_1 = 0")
    lines.append("ID_COP_2 = 1")
    lines.append("ID_ROB_1 = 2")
    lines.append("ID_ROB_2 = 3")
    lines.append("ID_BASE = 4")
    lines.append("")
    lines.append(_fmt("ROLE_FIRST", first, 8))
    lines.append(_fmt("ROLE_COUNT", count, 8))
    lines.append("")
    lines.append(_fmt("STEP_KIND", kind, 20))
    lines.append("")
    lines.append(_fmt("STEP_MS", ms, 12))
    lines.append("")
    lines.append(_fmt("STEP_ARG", arg, 20))
    lines.append("")
    lines.append("# === END GENERATED TABLES ===")
    lines.append("")
    lines.append("")
    lines.append("def step_first(role: number):")
    lines.append('    """Index of role\'s first step."""')
    lines.append("    return ROLE_FIRST[role]")
    lines.append("")
    lines.append("")
    lines.append("def step_count(role: number):")
    lines.append('    """How many steps role has."""')
    lines.append("    return ROLE_COUNT[role]")
    lines.append("")
    lines.append("")
    lines.append("def step_kind(role: number, i: number):")
    lines.append("    return STEP_KIND[ROLE_FIRST[role] + i]")
    lines.append("")
    lines.append("")
    lines.append("def step_ms(role: number, i: number):")
    lines.append("    return STEP_MS[ROLE_FIRST[role] + i]")
    lines.append("")
    lines.append("")
    lines.append("def step_arg(role: number, i: number):")
    lines.append("    return STEP_ARG[ROLE_FIRST[role] + i]")
    lines.append("")
    lines.append("")
    lines.append("def step_at(role: number, t_ms: number):")
    lines.append('    """Which step role is in at t_ms on the shared clock, or -1 past the end.')
    lines.append("")
    lines.append("    Walks from the start every call rather than caching a cursor. The table")
    lines.append("    is short and this runs at loop rate, but more importantly a cursor that")
    lines.append("    drifts out of step with the clock is a whole class of bug that cannot")
    lines.append("    happen if there is no cursor.")
    lines.append('    """')
    lines.append("    acc = 0")
    lines.append("    i = 0")
    lines.append("    n = ROLE_COUNT[role]")
    lines.append("    while i < n:")
    lines.append("        acc = acc + STEP_MS[ROLE_FIRST[role] + i]")
    lines.append("        if t_ms < acc:")
    lines.append("            return i")
    lines.append("        i = i + 1")
    lines.append("    return -1")
    lines.append("")
    lines.append("")
    lines.append("def step_start_ms(role: number, i: number):")
    lines.append('    """When step i begins on the shared clock."""')
    lines.append("    acc = 0")
    lines.append("    j = 0")
    lines.append("    while j < i:")
    lines.append("        acc = acc + STEP_MS[ROLE_FIRST[role] + j]")
    lines.append("        j = j + 1")
    lines.append("    return acc")
    lines.append("")
    lines.append("")
    lines.append("def role_total_ms(role: number):")
    lines.append('    """Total scripted time for role. All four must agree."""')
    lines.append("    return step_start_ms(role, ROLE_COUNT[role])")
    lines.append("")
    return "\n".join(lines)


def labels(sd):
    """Human-readable leg names, for the gates and the sim. Never reaches the robot."""
    roles, _ = build(sd)
    out = []
    for r in roles:
        out.append(list(r.label))
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--check", action="store_true",
                    help="exit 1 if robot/script.py is stale instead of writing it")
    args = ap.parse_args()

    sd = _cfg()
    text = render(sd)

    if args.check:
        if not os.path.exists(OUT_PATH):
            print("FAIL robot/script.py does not exist -- run python3 -m sim.gen_script")
            return 1
        with open(OUT_PATH) as fh:
            current = fh.read()
        if current != text:
            print("FAIL robot/script.py is stale -- run python3 -m sim.gen_script")
            return 1
        print("robot/script.py is up to date")
        return 0

    with open(OUT_PATH, "w") as fh:
        fh.write(text)

    roles, der = build(sd)
    names = ["COP1", "COP2", "ROB1", "ROB2"]
    print("wrote robot/script.py")
    print("  quarter lap %.3f cm, perimeter %.2f cm"
          % (der["quarter_lap"], der["perimeter"]))
    for i in range(4):
        print("  %-4s %2d steps, %6d ms" % (names[i], len(roles[i].kind), roles[i].total()))
    return 0


if __name__ == "__main__":
    sys.exit(main())
