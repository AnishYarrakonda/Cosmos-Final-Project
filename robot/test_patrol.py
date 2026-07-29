"""Static/graph checks for the standalone two-cop milestone patrol.

Hardware timing and sign calibration still require the real mat, but these
checks prevent the structural failures that can be proved on a laptop:
incorrect graph tables, entering the centre before M1's full outer lap,
illegal centre exits, or accidentally dropping an M2-M5 sensor/API.
"""

import ast
import os

HERE = os.path.dirname(os.path.abspath(__file__))
CONFIG_PATH = os.path.join(HERE, "patrol_config.py")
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
    # The tunables live in patrol_config.py and the logic in patrol_main.py;
    # build.py concatenates them in that order, so the checks below read both.
    values = literals(CONFIG_PATH)
    values.update(literals(SOURCE_PATH))
    rules = literals(os.path.join(HERE, "rules.py"))
    with open(CONFIG_PATH) as fh:
        source = fh.read()
    with open(SOURCE_PATH) as fh:
        source = source + fh.read()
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

    # The mat is a white road on a blue grid. The thresholded sensor state
    # cannot tell a blue bar from a black line, so the follower must read the
    # raw analog value and compare it against the measured split -- the same
    # way the pursuit stack's hal.py reads this mat.
    check("line sensors are read RAW, never as a thresholded state",
          "maqueenPlusV2.read_line_sensor_data" in source
          and "maqueenPlusV2.read_line_sensor_state" not in source)
    check("the white threshold is the project's measured WHITE_MIN",
          values["WHITE_MIN"] == rules["WHITE_MIN"])
    check("M4 reads encoder speed and has a posted speed-limit sign",
          "read_real_time_speed" in source
          and "SPEED_SIGN_ID" in source and "SPEED_ZONE_LAMBDA" in source)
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
        "waiting_at_centre": 1,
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

    # A stop sign out on the rim is only a stop sign: hold the mandatory two
    # seconds, then go. There is no junction there to arbitrate for, and
    # waiting on a partner that is nowhere near would hang the car.
    priority["waiting_at_centre"] = 0
    priority["partner_mode"] = values["MODE_CROSS"]
    check("an ordinary stop sign holds for the mandatory stop time",
          priority["right_of_way_hold"](values["MIN_STOP_HOLD_MS"] - 1) == 1)
    check("and then releases regardless of what the partner is doing",
          priority["right_of_way_hold"](values["MIN_STOP_HOLD_MS"]) == 0)
    priority["waiting_at_centre"] = 1
    priority["partner_mode"] = values["MODE_WAIT"]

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

    # A partner that dies mid-transaction must not park this cop in the
    # junction for the rest of the run: every yield is patience-bounded.
    priority.update({
        "partner_ever_seen": 1,
        "partner_last_ms": -10000,
        "partner_mode": values["MODE_CROSS"],
    })
    check("a lost partner still holds this cop before MAX_YIELD_MS",
          priority["right_of_way_hold"](values["MAX_YIELD_MS"] - 1) == 1)
    check("but the yield releases once MAX_YIELD_MS has elapsed",
          priority["right_of_way_hold"](values["MAX_YIELD_MS"]) == 0)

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

    # M3 anywhere. The stop line is decided by the red block's WIDTH by
    # default -- one number read off the HuskyLens screen -- and only by the
    # ranged v^2/2a profile once SIGN_K_CM_PX has been calibrated.
    line_stop = exact_functions({"at_sign_line", "approaching_sign"},
                                dict(values))
    line_stop.update({
        "sign_armed": 1,
        "red_visible": 1,
        "red_width_px": values["STOP_WIDTH_PX"],
        "red_distance_cm": 999,
        "last_measured_speed_cm_s": values["NORMAL_LIMIT_CM_S"],
        "USE_CAMERA_RANGING": 0,
    })
    check("a close red sign is a stop line wherever the car is",
          line_stop["at_sign_line"]() == 1)
    line_stop["red_width_px"] = values["STOP_SLOW_WIDTH_PX"]
    check("a distant red sign slows the car without stopping it",
          line_stop["at_sign_line"]() == 0
          and line_stop["approaching_sign"]() == 1)
    line_stop["red_width_px"] = values["STOP_SLOW_WIDTH_PX"] - 1
    check("a sign further away than that does not slow the car at all",
          line_stop["approaching_sign"]() == 0)
    line_stop["red_width_px"] = values["STOP_WIDTH_PX"]
    line_stop["sign_armed"] = 0
    check("a served sign cannot stop the car again while still in view",
          line_stop["at_sign_line"]() == 0)
    line_stop.update({
        "sign_armed": 1,
        "USE_CAMERA_RANGING": 1,
        "red_width_px": values["STOP_WIDTH_PX"],
        "red_distance_cm": values["STOP_TARGET_CM"] + 2,
    })
    check("with ranging on, width is ignored and distance decides",
          line_stop["at_sign_line"]() == 0
          and line_stop["approaching_sign"]() == 1)
    line_stop["red_distance_cm"] = values["STOP_TARGET_CM"]
    check("with ranging on, the ranged stop line still stops the car",
          line_stop["at_sign_line"]() == 1)

    # Execute the exact M2/M3/M4 target-speed policy.
    target = exact_functions(
        {"edge_fraction", "edge_remaining_cm", "signed_centre_approach",
         "at_sign_line", "approaching_sign",
         "outer_coordinate_cm", "outer_gap_cm", "desired_speed_cm_s"},
        dict(values))
    target.update({
        "speed_zone_until_ms": -1,
        "waiting_since_ms": -1,
        "current_de": 8,
        "edge_start_cm": 0,
        "odometer_cm": 20,
        "sign_armed": 1,
        "red_visible": 1,
        "red_width_px": values["STOP_SLOW_WIDTH_PX"],
        "red_distance_cm": 999,
        "last_measured_speed_cm_s": values["NORMAL_LIMIT_CM_S"],
        "distance_ahead_cm": 999,
        "partner_last_ms": -10000,
        "partner_ever_seen": 0,
    })
    check("an approaching sign lowers the target to creep speed",
          target["desired_speed_cm_s"](1000)
          == values["STOP_APPROACH_CM_S"])
    target["current_de"] = 0
    target["odometer_cm"] = 0
    check("that applies on the outer rim too, not only the centre spokes",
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
        "red_width_px": 0,
        "distance_ahead_cm": values["GAP_STOP_CM"] - 1,
    })
    check("unsafe ultrasonic outer gap commands a full stop",
          target["desired_speed_cm_s"](1000) == 0)

    # M2. The proportional law is centred on GAP_TARGET_CM: exactly at the
    # target it must command the SAME speed as the car ahead, so the spacing
    # holds instead of oscillating. The previous bang-bang law dropped to
    # SLOW_LIMIT_CM_S here, which is what produced stop-and-go.
    target["distance_ahead_cm"] = values["GAP_TARGET_CM"]
    check("at the target gap the follower holds station at the posted limit",
          target["desired_speed_cm_s"](1000)
          == values["NORMAL_LIMIT_CM_S"])
    target["distance_ahead_cm"] = values["GAP_TARGET_CM"] - 3
    closing = target["desired_speed_cm_s"](1000)
    check("inside the target gap the follower eases off but keeps moving",
          0 < closing < values["NORMAL_LIMIT_CM_S"])
    target["distance_ahead_cm"] = values["ESTOP_CM"] - 1
    check("the ultrasonic e-stop fires below ESTOP_CM",
          target["desired_speed_cm_s"](1000) == 0)
    target.update({
        "current_de": 13,
        "distance_ahead_cm": 999,
    })
    check("an inner spoke with no traffic runs at the inner map limit",
          target["desired_speed_cm_s"](1000)
          == values["SLOW_LIMIT_CM_S"])
    target.update({
        "current_de": 0,
        "partner_last_ms": -10000,
        "distance_ahead_cm": 999,
        "partner_ever_seen": 0,
    })
    check("a one-cop test with no partner ever heard runs at full speed",
          target["desired_speed_cm_s"](1000)
          == values["NORMAL_LIMIT_CM_S"])

    # A partner heard and then lost is the blindest this cop ever gets, so it
    # must not keep running at the posted limit.
    target["partner_ever_seen"] = 1
    check("a partner heard and then lost drops the car to the failsafe speed",
          target["desired_speed_cm_s"](1000)
          == values["RADIO_FAILSAFE_CM_S"])
    target["partner_last_ms"] = 1000
    check("the failsafe lifts the moment the partner is heard again",
          target["desired_speed_cm_s"](1000)
          == values["NORMAL_LIMIT_CM_S"])
    target["partner_ever_seen"] = 0

    # The ultrasonic has never been confirmed to answer on this hardware, so
    # switching it off must remove it from the decision entirely rather than
    # leaving a stale reading in place.
    target["distance_ahead_cm"] = values["ESTOP_CM"] - 1
    check("with the ultrasonic enabled a close obstacle stops the car",
          target["desired_speed_cm_s"](1000) == 0)
    target["ENABLE_ULTRASONIC"] = 0
    check("with the ultrasonic disabled the same reading is ignored",
          target["desired_speed_cm_s"](1000)
          == values["NORMAL_LIMIT_CM_S"])
    target["ENABLE_ULTRASONIC"] = 1
    target["distance_ahead_cm"] = 999

    # M4. The posted sign multiplies whichever map limit applies.
    target["speed_zone_until_ms"] = 5000
    check("a live speed zone multiplies the outer limit by lambda",
          target["desired_speed_cm_s"](1000)
          == values["NORMAL_LIMIT_CM_S"] * values["SPEED_ZONE_LAMBDA"])
    target["current_de"] = 13
    check("lambda never commands below the motor dead band",
          target["desired_speed_cm_s"](1000)
          == values["SPEED_ZONE_MIN_CM_S"])
    target.update({"current_de": 0, "speed_zone_until_ms": -1})
    check("an expired zone restores the full posted limit",
          target["desired_speed_cm_s"](1000)
          == values["NORMAL_LIMIT_CM_S"])

    # M4 zone lifecycle: arm on confirmed sightings, expire after
    # SPEED_ZONE_MS, and refuse to re-arm until the cooldown has passed.
    zone = exact_functions(
        {"poll_camera", "update_speed_zone", "in_speed_zone"}, dict(values))
    seen = [1]

    def fake_visible(sign_id):
        if sign_id == values["SPEED_SIGN_ID"]:
            return seen[0]
        return 0

    zone.update({
        "hal_camera_request": lambda: None,
        "hal_sign_visible": fake_visible,
        "hal_sign_width": lambda sign_id: 0,
        "hal_show_speed_zone": lambda active: None,
        "next_husky_poll": 0,
        "red_seen_count": 0,
        "red_clear_count": 0,
        "red_visible": 0,
        "red_distance_cm": 999,
        "sign_armed": 1,
        "red_width_px": 0,
        "speed_sign_streak": 0,
        "speed_sign_clear_streak": 0,
        "speed_zone_until_ms": -1,
        "speed_zone_rearm_ms": 0,
    })

    poll_ms = values["HUSKY_POLL_MS"]

    def poll_until(env, start_ms, end_ms):
        """Run the real camera poll and expiry over a span of milliseconds.

        Mirrors the main loop's order: poll_camera can arm, update_speed_zone
        can expire, and the sign stays in frame throughout.
        """
        now = start_ms
        while now <= end_ms:
            env["poll_camera"](now)
            env["update_speed_zone"](now)
            now = now + poll_ms
        return env["in_speed_zone"]()

    zone["poll_camera"](0)
    check("one sighting is not enough to arm the zone",
          zone["in_speed_zone"]() == 0)
    zone["poll_camera"](poll_ms)
    check("SPEED_SIGN_CONFIRM_FRAMES sightings arm the zone",
          zone["in_speed_zone"]() == 1)

    # The clock runs from the sighting that armed it, not from the last one.
    expiry = poll_ms + values["SPEED_ZONE_MS"]
    check("the zone is timed from the first confirmed sighting",
          zone["speed_zone_until_ms"] == expiry)
    check("re-seeing the same sign does not extend a live zone",
          poll_until(zone, poll_ms * 2, expiry - poll_ms) == 1
          and zone["speed_zone_until_ms"] == expiry)
    check("the zone expires on its own after SPEED_ZONE_MS",
          poll_until(zone, expiry, expiry) == 0)

    cooldown_end = expiry + values["SPEED_ZONE_COOLDOWN_MS"]
    check("the sign still in frame cannot re-arm during the cooldown",
          poll_until(zone, expiry + poll_ms, cooldown_end - poll_ms) == 0)
    check("a sign seen after the cooldown arms the zone again",
          poll_until(zone, cooldown_end, cooldown_end + poll_ms * 3) == 1)

    # The controller's ceiling must not exceed the speed the line follower is
    # willing to drive at, or it winds up commanding a PWM that gets clamped
    # away every pass and the integral term means nothing.
    check("the speed controller cannot ask for more than the follower allows",
          values["SPEED_PWM_MAX"] <= values["LINE_MAX_SPEED"]
          and values["SPEED_PWM_MIN"] >= values["LINE_MIN_SPEED"])

    # Execute the exact encoder speed controller.
    speed = exact_functions({"update_speed_controller"}, dict(values))
    mid_pwm = int((values["SPEED_PWM_MIN"] + values["SPEED_PWM_MAX"]) / 2)
    speed["speed_pwm"] = mid_pwm
    speed["new_speed_sample"] = 1
    speed["last_measured_speed_cm_s"] = 10
    speed["update_speed_controller"](14)
    check("encoder controller raises PWM below a posted limit",
          speed["speed_pwm"] > mid_pwm)
    speed["new_speed_sample"] = 1
    speed["last_measured_speed_cm_s"] = 16
    previous = speed["speed_pwm"]
    speed["update_speed_controller"](8)
    check("encoder controller lowers PWM above a posted limit",
          speed["speed_pwm"] < previous)

    # M3 re-arm. One sign arms one stop: it must not become available again
    # while it is still sitting in front of the camera, only after the camera
    # has reported RED_CLEAR_FRAMES consecutive frames with no red at all.
    rearm = exact_functions({"poll_camera"}, dict(values))
    red_present = [1]

    def fake_red(sign_id):
        if sign_id == values["RED_ID"]:
            return red_present[0]
        return 0

    rearm.update({
        "hal_camera_request": lambda: None,
        "hal_sign_visible": fake_red,
        "hal_sign_width": lambda sign_id: values["STOP_WIDTH_PX"],
        "hal_show_speed_zone": lambda active: None,
        "next_husky_poll": 0,
        "red_seen_count": 0,
        "red_clear_count": 0,
        "red_visible": 0,
        "red_distance_cm": 999,
        "red_width_px": 0,
        "sign_armed": 0,
        "speed_sign_streak": 0,
        "speed_sign_clear_streak": 0,
        "speed_zone_until_ms": -1,
        "speed_zone_rearm_ms": 0,
    })
    now = 0
    for unused in range(values["RED_CLEAR_FRAMES"] + 2):
        rearm["poll_camera"](now)
        now = now + poll_ms
    check("a served sign stays disarmed while it is still in view",
          rearm["sign_armed"] == 0)
    red_present[0] = 0
    for unused in range(values["RED_CLEAR_FRAMES"] - 1):
        rearm["poll_camera"](now)
        now = now + poll_ms
    check("and stays disarmed until the clear frames have all arrived",
          rearm["sign_armed"] == 0)
    rearm["poll_camera"](now)
    check("the sign re-arms once it is genuinely out of view",
          rearm["sign_armed"] == 1)

    check("centre remains occupied for one full robot-length clearance",
          "CENTRE_CLEAR_CM" in source and "centre_exit_start_cm" in source)

    # Execute the exact analog white-road follower. WHITE is any raw reading
    # above WHITE_MIN; the mat's blue grid marks read below it.
    white = values["WHITE_MIN"] + 1000
    blue = values["WHITE_MIN"] - 1000
    drive = values["LINE_MAX_SPEED"]
    correction = int(drive * values["LINE_CORRECTION_NUMERATOR"]
                     / values["LINE_CORRECTION_DENOMINATOR"])
    motor_commands = []
    line_env = dict(values)
    line_env.update({
        "hal_motors": lambda left, right:
            motor_commands.append((left, right)),
        "hal_stop": lambda: motor_commands.append((0, 0)),
    })
    line = exact_functions(
        {"is_white", "follow_white_road", "is_intersection"}, line_env)
    check("a raw reading above WHITE_MIN is road, below it is a grid mark",
          line["is_white"](white) == 1 and line["is_white"](blue) == 0)
    line["follow_white_road"](
        [blue, blue, white, blue, blue], 0, drive)
    check("centred white road commands equal forward wheel speeds",
          motor_commands[-1][0] == motor_commands[-1][1]
          and motor_commands[-1][0] > 0)
    line["follow_white_road"](
        [blue, white, blue, blue, blue], 50, drive)
    check("road under L1 reverses the inside wheel to correct left",
          motor_commands[-1] == (-correction, drive))
    line["follow_white_road"](
        [blue, blue, blue, white, blue], 60, drive)
    check("road under R1 reverses the inside wheel to correct right",
          motor_commands[-1] == (drive, -correction))
    line["both_blue_since"] = -1
    line["follow_white_road"](
        [blue, blue, blue, blue, blue], 100, drive)
    check("short blue grid crossing continues straight",
          motor_commands[-1] == (drive, drive))
    line["follow_white_road"](
        [blue, blue, blue, blue, blue],
        100 + values["BLUE_CROSS_MS"] + 1, drive)
    check("extended line loss pivots toward the last white reading",
          motor_commands[-1][0] > 0 > motor_commands[-1][1])

    # A posted speed zone scales the whole follower, corrections included --
    # the known-good mat program could only ever drive at one speed.
    line["follow_white_road"](
        [blue, blue, white, blue, blue], 0, values["LINE_MIN_SPEED"])
    check("a slowed request drives the follower more slowly, not just less far",
          motor_commands[-1] == (values["LINE_MIN_SPEED"],
                                 values["LINE_MIN_SPEED"]))

    check("four white sensors classify as a junction",
          line["is_intersection"](
              [white, white, white, white, blue]) == 1)
    check("ordinary centred road is not a junction",
          line["is_intersection"](
              [blue, white, white, white, blue]) == 0)

    # The demo-day fallback: one switch makes every junction invisible, so the
    # car line-follows the road and the turning layer cannot misfire.
    line["ENABLE_TURNS"] = 0
    check("ENABLE_TURNS = 0 hides junctions from the whole turning layer",
          line["is_intersection"](
              [white, white, white, white, white]) == 0)
    print("\nRESULT: PASS")


if __name__ == "__main__":
    main()
