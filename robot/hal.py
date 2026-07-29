# ============================================================================
# robot/hal.py -- every hardware call in the project, and nothing else.
#
# This is the ONLY file that names a vendor function. cop_main / robber_main /
# base_main talk to the robot exclusively through hal_* below, so porting to
# different hardware, or stubbing it out on a desk, means editing one file.
#
# PROVENANCE. The TypeScript function names, parameters and ranges below were
# read off the extensions' own source -- see robot/makecode_api_reference.py for
# URLs. The snake_case PYTHON spelling is MakeCode's mechanical conversion of
# those names and has NOT been observed in the editor. If flashing fails with
# "name is not defined", that is the first place to look: open MakeCode, drag
# the one block that failed, flip to the Python view, and correct the spelling
# here. Nothing outside this file needs to change.
#
# EXTENSION NAME TRAP: the V3 robot uses the extension called "V2". DFRobot
# merged V3 support into the V2 library and kept the old name, so searching the
# editor for "Maqueen Plus V3" finds nothing. Add both by URL:
#     https://github.com/DFRobot/pxt-DFRobot_MaqueenPlus_v20
#     https://github.com/DFRobot/pxt-DFRobot_HuskyLens
#
# Constants (MOTOR_PWM_MAX, RADIO_GROUP, RED_LEARNED_ID, ...) come from the
# generated table block in rules.py, which build.py concatenates ABOVE this file.
# ============================================================================

# Radio inbox. MakeCode's radio API is event-driven and this dialect has no
# queue type, so it is a fixed array plus a count, drained by polling. Nothing
# in the main loop is ever allowed to block waiting for a packet.
RADIO_INBOX_MAX = 16
radio_inbox = [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0]
radio_inbox_n = 0
hal_last_left_pct = 0
hal_last_right_pct = 0

def hal_init_common():
    maqueenPlusV2.i2c_init()
    radio.set_group(RADIO_GROUP)


def hal_init_base():
    # The base station is a BARE micro:bit -- no Maqueen underneath it. The
    # vendor's i2c_init() loops forever polling the robot board's version
    # register (flashing an X on the display) until it answers, so calling it
    # with no robot attached hangs the base at boot. The radio is the only
    # hardware the base owns.
    radio.set_group(RADIO_GROUP)


def hal_init_camera():
    # COLOR_RECOGNITION, not tag recognition. The HuskyLens runs ONE algorithm
    # at a time and the only thing this project asks of it is "is there a red
    # stop sign in front of me". Red itself is taught on the device: point the
    # camera at the sign, press the learn button, and it becomes id 1. There is
    # no way to do that from code, so it is a setup step, not a line here.
    huskylens.init_i2c()
    huskylens.init_mode(protocolAlgorithm.ALGORITHM_COLOR_RECOGNITION)


def hal_motors(left_pct: number, right_pct: number):
    global hal_last_left_pct, hal_last_right_pct
    hal_last_left_pct = left_pct
    hal_last_right_pct = right_pct
    # The extension takes an UNSIGNED 0..255 speed plus a separate direction
    # enum -- there is no signed form -- so sign and magnitude are split here.
    # Percent stays the interface to the rest of the program; this is the only
    # place that knows about 0..255.
    lmag = left_pct
    ldir = maqueenPlusV2.MyEnumDir.FORWARD
    if lmag < 0:
        lmag = -lmag
        ldir = maqueenPlusV2.MyEnumDir.BACKWARD
    rmag = right_pct
    rdir = maqueenPlusV2.MyEnumDir.FORWARD
    if rmag < 0:
        rmag = -rmag
        rdir = maqueenPlusV2.MyEnumDir.BACKWARD

    lpwm = (lmag * MOTOR_PWM_MAX) / 100
    rpwm = (rmag * MOTOR_PWM_MAX) / 100

    # Below roughly 30 PWM the motors do not have the torque to move the car at
    # all (DFRobot's own warning). Snap anything in the dead band up to the
    # floor, and a true zero all the way down, so "slow" never quietly becomes
    # "stalled" -- a stalled robot still believes it is driving, and the
    # time-based position estimate would run away from reality.
    if lpwm > 0 and lpwm < MOTOR_PWM_MIN:
        lpwm = MOTOR_PWM_MIN
    if rpwm > 0 and rpwm < MOTOR_PWM_MIN:
        rpwm = MOTOR_PWM_MIN

    if lpwm <= 0 and rpwm <= 0:
        maqueenPlusV2.control_motor_stop(maqueenPlusV2.MyEnumMotor.ALL_MOTOR)
        return
    maqueenPlusV2.control_motor(maqueenPlusV2.MyEnumMotor.LEFT_MOTOR, ldir, lpwm)
    maqueenPlusV2.control_motor(maqueenPlusV2.MyEnumMotor.RIGHT_MOTOR, rdir, rpwm)


def hal_stop():
    global hal_last_left_pct, hal_last_right_pct
    hal_last_left_pct = 0
    hal_last_right_pct = 0
    maqueenPlusV2.control_motor_stop(maqueenPlusV2.MyEnumMotor.ALL_MOTOR)


def hal_read_line_analog():
    """Five raw reflectance values, leftmost first.

    On V3, white is high reflectance (about 3800 in DFRobot's example) and a
    dark line is lower (about 2700). Unlike the digital patrol firmware, these
    values let drive.py deliberately follow a WHITE road on a dark mat.
    """
    vals = []
    vals.append(maqueenPlusV2.read_line_sensor_data(maqueenPlusV2.MyEnumLineSensor.SENSOR_L2))
    vals.append(maqueenPlusV2.read_line_sensor_data(maqueenPlusV2.MyEnumLineSensor.SENSOR_L1))
    vals.append(maqueenPlusV2.read_line_sensor_data(maqueenPlusV2.MyEnumLineSensor.SENSOR_M))
    vals.append(maqueenPlusV2.read_line_sensor_data(maqueenPlusV2.MyEnumLineSensor.SENSOR_R1))
    vals.append(maqueenPlusV2.read_line_sensor_data(maqueenPlusV2.MyEnumLineSensor.SENSOR_R2))
    return vals


def hal_read_line():
    # Use the same measured analog split as the standalone patrol. The built-in
    # digital patrol polarity is for black tape and was the source of the old
    # white-road failure.
    raw = hal_read_line_analog()
    out = []
    i = 0
    while i < NUM_LINE_SENSORS:
        if raw[i] > WHITE_MIN:
            out.append(1)
        else:
            out.append(0)
        i = i + 1
    return out


def hal_line_self_test():
    """Hold B at power-on to run this. Shows the five sensors live on the LED
    matrix until A is pressed: a lit column means that sensor is reading
    ON THE ROAD, after normalisation.

    This is how LINE_TAPE_VALUE gets measured, and it is the first thing to do
    on a mat nobody has driven on before. Sit the robot squarely on a road: the
    middle column should be lit and the outer ones dark. If it is exactly
    inverted, flip LINE_TAPE_VALUE in the config and rebuild. If every column is
    lit or every one is dark whatever you do, the threshold is wrong on the
    board itself and no software change will fix it.

    Then push the robot slowly over a junction. Every column should light at
    once. If they do not, that junction has no full-width bar of tape across it
    and the robot will drive past it without ever knowing -- see the mat prep
    note about stubbing the four T-junctions.
    """
    while True:
        if hal_button_a():
            while hal_button_a():
                hal_pause(10)
            hal_clear_display()
            return
        vals = hal_read_line()
        basic.clear_screen()
        i = 0
        while i < NUM_LINE_SENSORS:
            if vals[i] == 1:
                led.plot(i, 2)
                led.plot(i, 1)
                led.plot(i, 3)
            i = i + 1
        hal_pause(60)


def hal_read_distance_cm():
    return maqueenPlusV2.read_ultrasonic(DigitalPin.P13, DigitalPin.P14)


def hal_read_wheel_speeds():
    vals = []
    vals.append(maqueenPlusV2.read_real_time_speed(
        maqueenPlusV2.DirectionType2.LEFT))
    vals.append(maqueenPlusV2.read_real_time_speed(
        maqueenPlusV2.DirectionType2.RIGHT))
    return vals


def hal_red_in_view():
    # request() latches a frame; is_appear() reports on THAT frame, so the two
    # always go together. Returns True when the learned red colour is somewhere
    # in the picture -- there is no distance in this answer, which is why every
    # caller also checks the ultrasonic before deciding a sign is close enough
    # to stop for.
    huskylens.request()
    return huskylens.is_appear(RED_LEARNED_ID, HUSKYLENSResultType_t.HUSKYLENS_RESULT_BLOCK)


def hal_red_width():
    return huskylens.reade_box(RED_LEARNED_ID, Content1.WIDTH)


def hal_poll_red_width():
    huskylens.request()
    if huskylens.is_appear(
            RED_LEARNED_ID,
            HUSKYLENSResultType_t.HUSKYLENS_RESULT_BLOCK):
        return huskylens.reade_box(RED_LEARNED_ID, Content1.WIDTH)
    return 0


def hal_set_rgb(r: number, g: number, b: number):
    # The board exposes a fixed palette on this path rather than free 24-bit
    # colour, so the (r, g, b) contract is honoured by snapping to the nearest
    # palette entry. Only primaries are ever requested by this project.
    c = maqueenPlusV2.CarLightColors.BLACK
    if r > 0 and g > 0 and b > 0:
        c = maqueenPlusV2.CarLightColors.WHITE
    elif r > 0 and g > 0:
        c = maqueenPlusV2.CarLightColors.YELLOW
    elif r > 0 and b > 0:
        c = maqueenPlusV2.CarLightColors.PURPLE
    elif g > 0 and b > 0:
        c = maqueenPlusV2.CarLightColors.CYAN
    elif r > 0:
        c = maqueenPlusV2.CarLightColors.RED
    elif g > 0:
        c = maqueenPlusV2.CarLightColors.GREEN
    elif b > 0:
        c = maqueenPlusV2.CarLightColors.BLUE
    maqueenPlusV2.set_rgbl_led(maqueenPlusV2.DirectionType.ALL, c)


def hal_show_string(text: str):
    basic.show_string(text)


def hal_show_number(n: number):
    basic.show_number(n)


def hal_show_ok():
    basic.show_icon(IconNames.YES)


def hal_show_fail():
    basic.show_icon(IconNames.NO)


def hal_clear_display():
    basic.clear_screen()


def hal_radio_send(n: number):
    radio.send_number(n)


def hal_log(text: str):
    # Serial, not print() -- print() does not exist in this dialect. Only
    # visible with the micro:bit connected over USB and the editor's console
    # panel open; costs nothing when nobody is watching, so it is left in
    # rather than stripped after bring-up.
    serial.write_line(text)


def hal_radio_recv():
    # Non-blocking poll. Returns -1 when nothing is pending. The handler at the
    # bottom of each built program pushes into the inbox this drains.
    global radio_inbox_n
    if radio_inbox_n <= 0:
        return -1
    v = radio_inbox[0]
    i = 0
    while i < radio_inbox_n - 1:
        radio_inbox[i] = radio_inbox[i + 1]
        i = i + 1
    radio_inbox_n = radio_inbox_n - 1
    return v


def hal_button_a():
    return input.button_is_pressed(Button.A)


def hal_button_b():
    return input.button_is_pressed(Button.B)


def hal_millis():
    return input.running_time()


def hal_pause(ms: number):
    basic.pause(ms)
