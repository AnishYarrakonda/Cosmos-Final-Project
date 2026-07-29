"""Static/graph checks for the standalone two-cop milestone patrol.

Hardware timing and sign calibration still require the real mat, but these
checks prevent the structural failures that can be proved on a laptop:
incorrect graph tables, entering the centre before M1's full outer lap,
illegal centre exits, or accidentally dropping an M2-M5 sensor/API.
"""

import ast
import os

HERE = os.path.dirname(os.path.abspath(__file__))
SOURCE_PATH = os.path.join(HERE, "patrol_main.py")
BUILD_PATH = os.path.join(HERE, "build", "patrol.py")


def literals(path):
    with open(path) as fh:
        tree = ast.parse(fh.read(), filename=path)
    result = {}
    for node in tree.body:
        if not isinstance(node, ast.Assign):
            continue
        if len(node.targets) != 1 or not isinstance(node.targets[0], ast.Name):
            continue
        try:
            result[node.targets[0].id] = ast.literal_eval(node.value)
        except (ValueError, TypeError):
            pass
    return result


def exact_functions(names, extra):
    """Compile selected pure functions directly from patrol_main.py.

    This executes the implementation under test rather than a rewritten copy,
    while omitting the module-level hardware initialization and permanent loop.
    """
    with open(SOURCE_PATH) as fh:
        tree = ast.parse(fh.read(), filename=SOURCE_PATH)
    selected = []
    for node in tree.body:
        if isinstance(node, ast.FunctionDef) and node.name in names:
            selected.append(node)
    module = ast.Module(body=selected, type_ignores=[])
    ast.fix_missing_locations(module)
    env = {"number": float, "List": list, "int": int, "abs": abs, "len": len}
    env.update(extra)
    exec(compile(module, SOURCE_PATH, "exec"), env)
    return env


def check(label, condition):
    print("  %-66s %s" % (label, "PASS" if condition else "FAIL"))
    if not condition:
        raise AssertionError(label)


def centre_turn(de, transition, heads, centre):
    for turn in (0, 1, 2):
        out = transition[de * 4 + turn]
        if out >= 0 and heads[out] == centre:
            return turn
    return -1


def first_lap(start_de, values):
    transition = values["TRANSITION_FLAT"]
    heads = values["DE_HEAD"]
    patrol = values["SIDE_PATROL_TURN"]
    centre = values["NODE_CENTRE"]
    de = start_de
    visited = []
    for junction_number in range(1, 5):
        visited.append(heads[de])
        if junction_number < 4:
            turn = patrol[de]
        else:
            turn = centre_turn(de, transition, heads, centre)
        assert turn >= 0
        de = transition[de * 4 + turn]
        assert de >= 0
    return visited, de


def main():
    values = literals(SOURCE_PATH)
    rules = literals(os.path.join(HERE, "rules.py"))
    with open(SOURCE_PATH) as fh:
        source = fh.read()
    with open(BUILD_PATH) as fh:
        built = fh.read()

    check("patrol graph transitions match the simulator/robot rules",
          values["TRANSITION_FLAT"] == rules["TRANSITION_FLAT"])
    check("patrol directed-edge destinations match the canonical graph",
          values["DE_HEAD"] == rules["DE_HEAD"])
    check("patrol outer-loop turns match the canonical graph",
          values["SIDE_PATROL_TURN"] == rules["PATROL_TURN"])

    c1_nodes, c1_after = first_lap(0, values)
    c2_nodes, c2_after = first_lap(4, values)
    check("C1 visits RIGHT,BOTTOM,LEFT,TOP before entering centre",
          c1_nodes == [1, 2, 3, 0] and c1_after == 8)
    check("C2 visits LEFT,TOP,RIGHT,BOTTOM before entering centre",
          c2_nodes == [3, 0, 1, 2] and c2_after == 11)

    check("M2 ultrasonic gap sensing is present",
          "read_ultrasonic" in source and "GAP_TARGET_CM" in source)
    check("M3 reads learned red block width for distance/braking",
          "reade_box" in source and "BRAKE_DECEL_CM_S2" in source)
    check("M4 reads encoder speed and has both posted-limit IDs",
          "read_real_time_speed" in source
          and "SLOW_SIGN_ID" in source and "NORMAL_SIGN_ID" in source)
    check("M5 radio intent and wait-token modes are present",
          "MODE_WAIT" in source and "MODE_CROSS" in source
          and "radio.on_received_number" in source)
    check("generated patrol contains the same milestone implementation",
          "def choose_milestone_turn" in built
          and "def right_of_way_hold" in built
          and "def update_speed_controller" in built)
    program_start = source.index('basic.show_string("M")')
    check("Maqueen I2C initialization precedes the first motor command",
          source.index("hal_init()", program_start)
          < source.index("hal_stop()", program_start))

    # Execute the exact route selector from the micro:bit source.
    route_env = dict(values)
    route_env["randint"] = lambda low, high: low
    route = exact_functions(
        {"physical_turn_for", "road_to_centre_turn",
         "choose_milestone_turn"}, route_env)
    for start_de, expected_nodes, expected_centre_de in (
            (0, [1, 2, 3, 0], 8),
            (4, [3, 0, 1, 2], 11)):
        route["outer_junction_count"] = 0
        route["outer_lap_complete"] = 0
        route["inner_trip_active"] = 0
        de = start_de
        seen = []
        for unused in range(4):
            seen.append(values["DE_HEAD"][de])
            turn = route["choose_milestone_turn"](de)
            de = values["TRANSITION_FLAT"][de * 4 + turn]
        check("exact route function completes outer lap from DE%d" % start_de,
              seen == expected_nodes and de == expected_centre_de)
    check("clockwise top/bottom cusp uses a physical left pivot",
          route["physical_turn_for"](2, values["TURN_STRAIGHT"])
          == values["TURN_LEFT"]
          and route["physical_turn_for"](6, values["TURN_STRAIGHT"])
          == values["TURN_LEFT"])
    check("side-junction logical straight remains physically straight",
          route["physical_turn_for"](0, values["TURN_STRAIGHT"])
          == values["TURN_STRAIGHT"]
          and route["physical_turn_for"](4, values["TURN_STRAIGHT"])
          == values["TURN_STRAIGHT"])
    route["outer_lap_complete"] = 1
    route["inner_trip_active"] = 0
    route["partner_mode"] = values["MODE_WAIT"]
    route["partner_de"] = 11
    route["randint"] = lambda low, high: low
    first_exit = route["choose_milestone_turn"](8)
    route["randint"] = lambda low, high: high
    last_exit = route["choose_milestone_turn"](8)
    check("centre exits never enter the waiting partner's approach road",
          values["TRANSITION_FLAT"][8 * 4 + first_exit] != 10
          and values["TRANSITION_FLAT"][8 * 4 + last_exit] != 10)

    # Execute the exact wait-token priority function.
    priority_values = dict(values)
    priority_values.update({
        "waiting_since_ms": 0,
        "waiting_token": 9,
        "partner_last_ms": 2000,
        "partner_mode": values["MODE_WAIT"],
        "partner_de": 11,
        "partner_wait_token": 9,
        "partner_ever_seen": 1,
        "my_id": 0,
        "partner_id": 1,
    })
    priority = exact_functions({"right_of_way_hold"}, priority_values)
    check("simultaneous centre arrival lets C1 proceed",
          priority["right_of_way_hold"](2000) == 0)
    priority["my_id"] = 1
    priority["partner_id"] = 0
    priority["partner_de"] = 8
    check("simultaneous centre arrival makes C2 yield",
          priority["right_of_way_hold"](2000) == 1)
    priority["my_id"] = 0
    priority["partner_id"] = 1
    priority["waiting_token"] = 20
    priority["partner_wait_token"] = 10
    check("later arrival yields even when it has lower ID",
          priority["right_of_way_hold"](3000) == 1)
    priority["my_id"] = 1
    priority["partner_id"] = 0
    priority["waiting_token"] = 10
    priority["partner_wait_token"] = 20
    check("earlier arrival proceeds even when it has higher ID",
          priority["right_of_way_hold"](3000) == 0)
    priority["partner_mode"] = values["MODE_CROSS"]
    check("crossing intent keeps the other cop stopped",
          priority["right_of_way_hold"](3000) == 1)
    priority["partner_last_ms"] = -10000
    check("radio silence fails safe at the centre",
          priority["right_of_way_hold"](3000) == 1)
    priority["partner_ever_seen"] = 0
    check("a one-cop test does not wait forever for a nonexistent partner",
          priority["right_of_way_hold"](3000) == 0)

    # Execute the exact radio encoder/decoder fields at their boundaries.
    packet = exact_functions(
        {"edge_fraction", "pack_state", "packet_sender", "packet_de",
         "packet_fraction", "packet_arrival", "packet_mode"},
        dict(values))
    packet["my_id"] = 1
    packet["current_de"] = 15
    packet["odometer_cm"] = values["DE_LEN_CM"][15] * 0.75
    packet["edge_start_cm"] = 0
    packet["waiting_since_ms"] = 1000
    packet["waiting_token"] = 4321
    message = packet["pack_state"](5000)
    check("radio packet remains inside signed 32-bit range",
          0 <= message <= 2147483647)
    check("radio packet round-trips cop ID and directed edge",
          packet["packet_sender"](message) == 1
          and packet["packet_de"](message) == 15)
    check("radio packet round-trips fixed arrival and WAIT mode",
          packet["packet_arrival"](message) == 4321
          and packet["packet_mode"](message) == values["MODE_WAIT"])
    check("radio packet fraction round-trips within one percent",
          abs(packet["packet_fraction"](message) - 0.75) <= 0.011)

    # Exact outer-loop spacing, including wrap-around and behind rejection.
    gap = exact_functions(
        {"edge_fraction", "outer_coordinate_cm", "outer_gap_cm"},
        dict(values))
    gap["current_de"] = 0
    gap["edge_start_cm"] = 0
    gap["odometer_cm"] = 0
    gap["partner_last_ms"] = 1000
    gap["partner_de"] = 0
    gap["partner_frac"] = 0.5
    check("outer gap measures a partner ahead on the same edge",
          abs(gap["outer_gap_cm"](1000)
              - values["DE_LEN_CM"][0] * 0.5) < 0.01)
    gap["partner_de"] = 6
    gap["partner_frac"] = 0.9
    check("outer gap rejects a vehicle that is actually behind",
          gap["outer_gap_cm"](1000) == 999)
    gap["partner_last_ms"] = -10000
    check("outer gap ignores stale radio coordinates",
          gap["outer_gap_cm"](1000) == 999)

    # Execute the exact M2/M3/M4 target-speed policy.
    target = exact_functions(
        {"edge_fraction", "edge_remaining_cm", "signed_centre_approach",
         "outer_coordinate_cm", "outer_gap_cm", "desired_speed_cm_s"},
        dict(values))
    target.update({
        "posted_limit_cm_s": values["NORMAL_LIMIT_CM_S"],
        "waiting_since_ms": -1,
        "current_de": 8,
        "edge_start_cm": 0,
        "odometer_cm": 20,
        "sign_served": 0,
        "red_visible": 1,
        "red_distance_cm": values["STOP_TARGET_CM"] + 2,
        "last_measured_speed_cm_s": values["NORMAL_LIMIT_CM_S"],
        "distance_ahead_cm": 999,
        "partner_last_ms": -10000,
    })
    check("camera braking lowers a signed approach to creep speed",
          target["desired_speed_cm_s"](1000)
          == values["STOP_APPROACH_CM_S"])
    target["waiting_since_ms"] = 900
    check("a stop-line wait always commands zero speed",
          target["desired_speed_cm_s"](1000) == 0)
    target.update({
        "waiting_since_ms": -1,
        "current_de": 0,
        "odometer_cm": 0,
        "red_visible": 0,
        "distance_ahead_cm": values["GAP_STOP_CM"] - 1,
    })
    check("unsafe ultrasonic outer gap commands a full stop",
          target["desired_speed_cm_s"](1000) == 0)
    target["distance_ahead_cm"] = values["GAP_TARGET_CM"]
    check("outer gap inside the tolerance band commands slow speed",
          target["desired_speed_cm_s"](1000)
          == values["SLOW_LIMIT_CM_S"])
    target.update({
        "current_de": 13,
        "distance_ahead_cm": 999,
        "posted_limit_cm_s": values["SLOW_LIMIT_CM_S"],
    })
    check("instructor-defined inner-track zone enforces slow speed",
          target["desired_speed_cm_s"](1000)
          == values["SLOW_LIMIT_CM_S"])
    target.update({
        "current_de": 0,
        "speed_marker_seen": 0,
        "partner_last_ms": -10000,
        "distance_ahead_cm": 999,
    })
    check("instructor-defined outer-track zone restores normal speed",
          target["desired_speed_cm_s"](1000)
          == values["NORMAL_LIMIT_CM_S"])
    target["speed_marker_seen"] = 1
    target["posted_limit_cm_s"] = values["SLOW_LIMIT_CM_S"]
    check("optional learned speed marker overrides the map zone",
          target["desired_speed_cm_s"](1000)
          == values["SLOW_LIMIT_CM_S"])

    # Execute the exact encoder speed controller.
    speed = exact_functions({"update_speed_controller"}, dict(values))
    speed["speed_pwm"] = 75
    speed["new_speed_sample"] = 1
    speed["last_measured_speed_cm_s"] = 10
    speed["update_speed_controller"](14)
    check("encoder controller raises PWM below a posted limit",
          speed["speed_pwm"] > 75)
    speed["new_speed_sample"] = 1
    speed["last_measured_speed_cm_s"] = 16
    previous = speed["speed_pwm"]
    speed["update_speed_controller"](8)
    check("encoder controller lowers PWM above a posted limit",
          speed["speed_pwm"] < previous)

    # Regression checks for the two defects found during the logic audit.
    poll_camera_src = source[source.index("def poll_camera"):
                             source.index("def edge_fraction")]
    check("camera clear cannot re-arm the same sign before the junction",
          "sign_served = 0" not in poll_camera_src)
    check("centre remains occupied for one full robot-length clearance",
          "CENTRE_CLEAR_CM" in source and "centre_exit_start_cm" in source)

    # Execute the exact digital L1/M/R1 tutorial follower.
    motor_commands = []
    line_env = dict(values)
    line_env.update({
        "hal_motors": lambda left, right:
            motor_commands.append((left, right)),
        "hal_stop": lambda: motor_commands.append((0, 0)),
    })
    line = exact_functions(
        {"is_white", "follow_white_road", "is_intersection"}, line_env)
    line["follow_white_road"](
        [0, 0, 1, 0, 0], 0, 75)
    check("centred white road commands equal forward wheel speeds",
          motor_commands[-1][0] == motor_commands[-1][1]
          and motor_commands[-1][0] > 0)
    line["follow_white_road"](
        [0, 1, 1, 0, 0], 50, 75)
    check("tutorial 110 pattern steers the robot left",
          motor_commands[-1][0] < motor_commands[-1][1])
    line["follow_white_road"](
        [0, 1, 0, 0, 0], 60, 75)
    check("tutorial 100 pattern makes a hard left correction",
          motor_commands[-1] == (0, 75))
    line["follow_white_road"](
        [0, 0, 1, 1, 0], 70, 75)
    check("tutorial 011 pattern steers the robot right",
          motor_commands[-1][0] > motor_commands[-1][1])
    line["follow_white_road"](
        [0, 0, 0, 1, 0], 80, 75)
    check("tutorial 001 pattern makes a hard right correction",
          motor_commands[-1] == (75, 0))
    line["both_blue_since"] = -1
    line["follow_white_road"](
        [0, 0, 0, 0, 0], 100, 75)
    check("short blue grid crossing continues straight",
          motor_commands[-1] == (75, 75))
    line["follow_white_road"](
        [0, 0, 0, 0, 0],
        100 + values["BLUE_CROSS_MS"] + 1, 75)
    check("extended line loss pivots toward the last white reading",
          motor_commands[-1][0] > 0 > motor_commands[-1][1])
    check("four white sensors classify as a junction",
          line["is_intersection"](
              [1, 1, 1, 1, 0]) == 1)
    check("ordinary centred road is not a junction",
          line["is_intersection"](
              [0, 1, 1, 1, 0]) == 0)
    print("\nRESULT: PASS")


if __name__ == "__main__":
    main()
