"""Behavioural tests for robot/drive.py, on a fake robot.

drive.py is the layer between the decisions and the wheels: where the robot is,
whether it is at a junction, and what a turn physically costs. None of it was
ever tested, because it calls hal_* and hal_* calls a vendor extension that only
exists on the micro:bit. The static gate in test_robot.py proves the names
resolve; it cannot notice that the position estimate jumps backwards.

So: exec rules.py for the constants, bolt on a fake HAL with a clock we control,
exec drive.py on top, and drive the thing.

Every test here is a bug that was actually in this file.

    python3 robot/test_drive.py
"""

import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))

FAILURES = []


def check(name, ok, detail=""):
    print("  %-56s %s" % (name, "PASS" if ok else "FAIL"))
    if not ok:
        FAILURES.append(name + ("  " + detail if detail else ""))


# --------------------------------------------------------------------------
# THE FAKE ROBOT
# --------------------------------------------------------------------------

def fresh_robot():
    """A namespace holding rules.py + a fake HAL + drive.py, wired together.

    Returned as a dict because that is what exec() populates and what the
    concatenated micro:bit program actually is: one flat namespace, no modules.
    """
    ns = {}
    with open(os.path.join(HERE, "rules.py")) as fh:
        exec(compile(fh.read(), "rules.py", "exec"), ns)

    log = {"clock": 0, "motors": [], "pauses": [],
           "analog": [2700, 3600, 3800, 3600, 2700],
           "pivot_reads": 0, "last_motor": (0, 0)}

    def hal_millis():
        return log["clock"]

    def hal_pause(ms):
        # A pause really does pass time on the robot, and the position
        # integrator is paid out in wall-clock milliseconds, so the fake clock
        # has to move here or every pivot would look free.
        log["clock"] = log["clock"] + ms

    def hal_motors(l, r):
        ns["hal_last_left_pct"] = l
        ns["hal_last_right_pct"] = r
        log["last_motor"] = (l, r)
        if l * r >= 0:
            log["pivot_reads"] = 0
        log["motors"].append((log["clock"], l, r))

    def hal_stop():
        ns["hal_last_left_pct"] = 0
        ns["hal_last_right_pct"] = 0
        log["last_motor"] = (0, 0)
        log["motors"].append((log["clock"], 0, 0))

    def nothing(*a):
        return None

    def hal_read_line_analog():
        return list(log["analog"])

    def hal_read_line():
        l, r = log["last_motor"]
        if l * r < 0:
            log["pivot_reads"] += 1
            if log["pivot_reads"] <= 20:
                return [0, 0, 0, 0, 0]
            return [0, 0, 1, 0, 0]
        return [1 if v > ns["WHITE_MIN"] else 0 for v in log["analog"]]

    def hal_read_wheel_speeds():
        speed_cm_s = ns["SPEEDS"][ns["cmd_speed_idx"]] * 2.54
        return [speed_cm_s, speed_cm_s]

    ns.update({
        "hal_millis": hal_millis,
        "hal_pause": hal_pause,
        "hal_motors": hal_motors,
        "hal_stop": hal_stop,
        "hal_read_line_analog": hal_read_line_analog,
        "hal_read_line": hal_read_line,
        "hal_read_wheel_speeds": hal_read_wheel_speeds,
        "hal_last_left_pct": 0,
        "hal_last_right_pct": 0,
        "hal_show_number": nothing,
        "hal_show_string": nothing,
        "hal_show_ok": nothing,
        "hal_clear_display": nothing,
        "hal_button_a": lambda: False,
        "hal_button_b": lambda: False,
        "_log": log,
    })

    with open(os.path.join(HERE, "drive.py")) as fh:
        exec(compile(fh.read(), "drive.py", "exec"), ns)
    return ns


def advance(ns, ms):
    """Move the clock and let the robot integrate, the way the main loop does."""
    pct = ns["SPEED_PCT"][ns["cmd_speed_idx"]]
    ns["hal_last_left_pct"] = pct
    ns["hal_last_right_pct"] = pct
    ns["_log"]["clock"] += ms
    ns["update_position"]()


def all_on(ns):
    out = []
    i = 0
    while i < ns["NUM_LINE_SENSORS"]:
        out.append(1)
        i += 1
    return out


def centred(ns):
    return [0, 0, 1, 0, 0]


def confirm_junction(ns):
    result = 0
    i = 0
    while i < ns["JUNCTION_CONFIRM_FRAMES"]:
        result = ns["at_junction"](all_on(ns))
        i += 1
    return result


# --------------------------------------------------------------------------
# 1. POSITION
# --------------------------------------------------------------------------

def test_stopping_does_not_move_the_estimate():
    """A cop held at a four-way stop for a second was credited with seven
    inches of road, because the estimate extrapolated (now - entry) * speed."""
    ns = fresh_robot()
    ns["anchor_at"](0, 0.0)
    ns["set_cmd_speed"](ns["SPD_CRUISE"])
    advance(ns, 1000)
    moving = ns["my_frac"]
    ns["set_cmd_speed"](ns["SPD_STOP"])
    advance(ns, 1000)
    advance(ns, 1000)
    check("a stopped robot's position does not advance",
          abs(ns["my_frac"] - moving) < 1e-9,
          "%.4f -> %.4f" % (moving, ns["my_frac"]))


def test_slowing_down_does_not_teleport_backwards():
    """The old form recomputed the WHOLE road at the CURRENT speed, so the
    instant cop_speed returned SPD_STOP the estimate collapsed to zero -- and
    the robot broadcast that it had gone back to the start of the road."""
    ns = fresh_robot()
    ns["anchor_at"](0, 0.0)
    ns["set_cmd_speed"](ns["SPD_FAST"])
    advance(ns, 400)
    advance(ns, 400)
    before = ns["my_frac"]
    ns["set_cmd_speed"](ns["SPD_SLOW"])
    advance(ns, 200)
    check("slowing down never moves the estimate backwards",
          ns["my_frac"] >= before - 1e-12,
          "%.4f -> %.4f" % (before, ns["my_frac"]))
    ns["set_cmd_speed"](ns["SPD_STOP"])
    advance(ns, 200)
    check("stopping never moves the estimate backwards",
          ns["my_frac"] >= before - 1e-12)


def test_a_stalled_loop_is_not_paid_out_as_inches():
    ns = fresh_robot()
    ns["anchor_at"](0, 0.0)
    ns["set_cmd_speed"](ns["SPD_FAST"])
    advance(ns, 5000)                       # one enormous hitch
    capped = ns["POS_MAX_STEP_MS"] / 1000.0 * ns["SPEEDS"][ns["SPD_FAST"]]
    check("one stalled pass credits at most POS_MAX_STEP_MS of travel",
          abs(ns["my_frac"] * ns["DE_LEN"][0] - capped) < 1e-6,
          "%.3f in" % (ns["my_frac"] * ns["DE_LEN"][0]))


def test_lost_is_measured_in_distance_not_time():
    """A robot that waited thirty seconds for a blocked lane has not missed a
    junction. Timed, it declared itself lost and crawled for the rest of the
    demo."""
    ns = fresh_robot()
    ns["anchor_at"](0, 0.0)
    ns["set_cmd_speed"](ns["SPD_STOP"])
    i = 0
    while i < 100:
        advance(ns, 300)
        i += 1
    check("30 s stopped does not count as lost", ns["is_lost"] == 0)
    ns["set_cmd_speed"](ns["SPD_FAST"])
    i = 0
    while i < 60:
        advance(ns, 300)
        i += 1
    check("driving twice the length of the road does count as lost",
          ns["is_lost"] == 1)


# --------------------------------------------------------------------------
# 2. JUNCTIONS
# --------------------------------------------------------------------------

def test_one_junction_is_taken_once():
    """A pivot swings the car without moving it off the crossing, so the very
    next pass of the main loop saw the same all-five and turned again. Left
    alone it pivots on one square of tape until somebody picks it up."""
    ns = fresh_robot()
    ns["anchor_at"](0, 0.0)
    ns["set_cmd_speed"](ns["SPD_CRUISE"])
    check("the first arrival at a crossing is a junction",
          confirm_junction(ns) == 1)
    ns["take_junction"](ns["TURN_STRAIGHT"])
    n = 0
    i = 0
    while i < 50:                            # 50 passes still sitting on it
        if ns["at_junction"](all_on(ns)) == 1:
            n += 1
        ns["_log"]["clock"] += 20
        i += 1
    check("standing on the crossing afterwards is not a second junction",
          n == 0, "%d re-triggers" % n)


def test_printed_t_junction_patterns():
    ns = fresh_robot()
    check("three-white road shoulder is not a junction",
          ns["bar_on_junction"]([1, 1, 1, 0, 0]) == 0)
    check("four-white crossing is a junction",
          ns["bar_on_junction"]([1, 1, 1, 1, 0]) == 1)
    check("centred wide road (01110) is not a junction",
          ns["bar_on_junction"]([0, 1, 1, 1, 0]) == 0)
    check("ordinary one-sensor line is not a junction",
          ns["bar_on_junction"](centred(ns)) == 0)


def test_it_re_arms_once_it_has_driven_clear():
    ns = fresh_robot()
    ns["anchor_at"](0, 0.0)
    ns["take_junction"](ns["TURN_STRAIGHT"])
    ns["_log"]["clock"] += ns["JUNCTION_CLEAR_MS"] + 50
    check("time alone does not re-arm it -- it must SEE clear tape first",
          ns["at_junction"](all_on(ns)) == 0)
    ns["at_junction"](centred(ns))           # bar now over ordinary road
    check("after driving clear, the next crossing counts again",
          confirm_junction(ns) == 1)


def test_clear_tape_alone_does_not_re_arm_it():
    """A pivot can leave the bar half on the band, flickering. One dropout must
    not be enough."""
    ns = fresh_robot()
    ns["anchor_at"](0, 0.0)
    ns["take_junction"](ns["TURN_RIGHT"])    # this pivot already burns time
    ns["at_junction"](centred(ns))
    ns["_log"]["clock"] = 0                  # pretend no time has passed at all
    ns["junction_deaf_until_ms"] = 500
    check("a flicker of clear tape inside the deaf window does not re-arm",
          ns["at_junction"](all_on(ns)) == 0)


def test_a_turn_costs_the_time_the_simulator_charges():
    ns = fresh_robot()
    ns["anchor_at"](0, 0.0)
    t0 = ns["_log"]["clock"]
    ns["take_junction"](ns["TURN_RIGHT"])
    spent = ns["_log"]["clock"] - t0
    minimum = (ns["JUNCTION_BRAKE_MS"] + ns["JUNCTION_CENTER_MS"]
               + ns["SENSOR_TURN_MIN_MS"])
    maximum = (ns["JUNCTION_BRAKE_MS"] + ns["JUNCTION_CENTER_MS"]
               + ns["SENSOR_TURN_MAX_MS"])
    check("a 90 degree turn centres then sensor-acquires its exit",
          minimum <= spent <= maximum,
          "%d ms, expected %d..%d" % (spent, minimum, maximum))


def test_a_junction_re_anchors_the_estimate():
    ns = fresh_robot()
    ns["anchor_at"](0, 0.0)
    ns["set_cmd_speed"](ns["SPD_FAST"])
    advance(ns, 400)
    ns["take_junction"](ns["TURN_STRAIGHT"])
    check("position resets to the start of the new road",
          ns["my_frac"] == 0.0 and ns["edge_in"] == 0.0)
    # And the pivot's own milliseconds must not then be paid out as travel.
    advance(ns, 0)
    check("the time spent pivoting is not credited as distance",
          ns["my_frac"] == 0.0, "%.4f" % ns["my_frac"])


# --------------------------------------------------------------------------
# 3. U-TURNS AND THE BANK
# --------------------------------------------------------------------------

def test_a_uturn_lands_on_the_same_patch_of_road():
    ns = fresh_robot()
    ns["anchor_at"](0, 0.25)
    before_edge = ns["DE_EDGE"][ns["my_de"]]
    ns["do_uturn"]()
    check("a U-turn stays on the same physical road",
          ns["DE_EDGE"][ns["my_de"]] == before_edge)
    check("and 0.25 along one way is 0.75 along the other",
          abs(ns["my_frac"] - 0.75) < 1e-9, "%.4f" % ns["my_frac"])


def test_leaving_the_bank_actually_turns_onto_the_road():
    """The robber parks nose-on to the road, so driving forward puts it ACROSS
    the line. Without the pivot it handed over to the line follower sitting
    sideways on the tape, which reads as a junction, and it turned at random."""
    ns = fresh_robot()
    ns["join_from_bank"](ns["BANK_DE"])
    check("it ends up on the road it chose", ns["my_de"] == ns["BANK_DE"])
    check("at the bank's own position along it",
          abs(ns["my_frac"] - ns["BANK_FRAC"]) < 1e-9)
    pivots = 0
    for _t, l, r in ns["_log"]["motors"]:
        if l != 0 and r != 0 and (l > 0) != (r > 0):
            pivots += 1
    check("and it pivoted to get there", pivots >= 1, "%d pivots" % pivots)


def test_the_two_ways_out_of_the_bank_pivot_opposite_ways():
    a = fresh_robot()
    a["join_from_bank"](a["BANK_DE"])
    b = fresh_robot()
    b["join_from_bank"](b["DE_REVERSE"][b["BANK_DE"]])

    def swing(ns):
        for _t, l, r in ns["_log"]["motors"]:
            if l != 0 and r != 0 and (l > 0) != (r > 0):
                return 1 if l > 0 else -1
        return 0

    check("the two exits swing opposite ways", swing(a) == -swing(b) != 0,
          "%d vs %d" % (swing(a), swing(b)))
    check("the far exit mirrors the fraction",
          abs(b["my_frac"] - (1.0 - b["BANK_FRAC"])) < 1e-9)


def test_the_bank_join_is_not_read_as_a_junction():
    ns = fresh_robot()
    ns["join_from_bank"](ns["BANK_DE"])
    check("sitting across the tape after the join is not a junction",
          ns["at_junction"](all_on(ns)) == 0)


# --------------------------------------------------------------------------
# 4. LINE FOLLOWING
# --------------------------------------------------------------------------

def test_the_analog_follower_steers_toward_white():
    ns = fresh_robot()
    ns["_log"]["analog"] = [2700, 2800, 3000, 3700, 3900]
    ns["follow_line"](centred(ns), 30)
    _t, left, right = ns["_log"]["motors"][-1]
    check("brighter white road to the right turns right",
          left > right, "%s/%s" % (left, right))
    ns["_log"]["analog"] = [3900, 3700, 3000, 2800, 2700]
    ns["follow_line"](centred(ns), 30)
    _t, left, right = ns["_log"]["motors"][-1]
    check("brighter white road to the left turns left",
          right > left, "%s/%s" % (left, right))


def main():
    print("robot/drive.py -- behavioural gate on a fake robot\n")
    for fn in [
        test_stopping_does_not_move_the_estimate,
        test_slowing_down_does_not_teleport_backwards,
        test_a_stalled_loop_is_not_paid_out_as_inches,
        test_lost_is_measured_in_distance_not_time,
        test_one_junction_is_taken_once,
        test_printed_t_junction_patterns,
        test_it_re_arms_once_it_has_driven_clear,
        test_clear_tape_alone_does_not_re_arm_it,
        test_a_turn_costs_the_time_the_simulator_charges,
        test_a_junction_re_anchors_the_estimate,
        test_a_uturn_lands_on_the_same_patch_of_road,
        test_leaving_the_bank_actually_turns_onto_the_road,
        test_the_two_ways_out_of_the_bank_pivot_opposite_ways,
        test_the_bank_join_is_not_read_as_a_junction,
        test_the_analog_follower_steers_toward_white,
    ]:
        fn()
    print()
    if FAILURES:
        print("RESULT: FAIL -- %d check(s)" % len(FAILURES))
        for f in FAILURES:
            print("    %s" % f)
        return 1
    print("RESULT: PASS")
    return 0


if __name__ == "__main__":
    sys.exit(main())
