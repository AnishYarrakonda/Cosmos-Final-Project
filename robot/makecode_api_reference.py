# MakeCode API reference -- Maqueen Plus V3 + HuskyLens
#
# PROVENANCE, read this before trusting anything below.
#
# 2026-07-26 UPDATE: most spellings below are now OBSERVED, not inferred. Recovered
# from this browser's own MakeCode IndexedDB workspace: on 2026-07-24 the projects
# `pursuit-verify` (a hal call test) and `pursuit-patrol` (a full 21 KB program in
# our dialect) were saved from the PYTHON editor, and the editor produced complete
# TypeScript conversions of both -- `pursuit-verify` runs in the simulator. The
# converter only maps a Python name onto a TS symbol it can resolve, so every
# name appearing in those converted pairs is a spelling the real editor accepts:
#
#   OBSERVED functions: maqueenPlusV2.i2c_init / control_motor / control_motor_stop
#     / read_line_sensor_state / read_line_sensor_data / read_ultrasonic
#     / set_rgbl_led / read_real_time_speed / pid_control_angle / pid_control_distance;
#     huskylens.init_i2c / init_mode / request / is_appear;
#     radio.set_group / send_number / on_received_number;
#     basic.show_string / show_number / show_icon / clear_screen / pause;
#     input.button_is_pressed / running_time; led.plot
#   OBSERVED namespaces keep their TS camelCase: maqueenPlusV2, huskylens.
#   OBSERVED enum rule, across five enums: TS CamelCase members become Python
#     SCREAMING_SNAKE (AllMotor -> ALL_MOTOR, Forward -> FORWARD, SensorM ->
#     SENSOR_M, All -> ALL, Red -> RED); members already SCREAMING in TS pass
#     through unchanged (ALGORITHM_TAG_RECOGNITION observed; so
#     ALGORITHM_COLOR_RECOGNITION, same shape, passes the same way).
#     HUSKYLENSResultType_t.HUSKYLENS_RESULT_BLOCK observed verbatim.
#
# Caveats that keep bring-up honest:
#   * The 7/24 pastes of the FULL cop/robber builds saved as Python but their TS
#     conversion is an empty stub -- they were never compiled in-editor. The
#     current builds still need their first real compile (bringup §4.0 step 4).
#   * huskylens.readeBox (box geometry, DFRobot's own typo) is confirmed in the
#     extension's TS source and README but has NOT been observed converted; by
#     the observed rule it should be `huskylens.reade_box(id, Content1.WIDTH)`
#     with Content1 { X_CENTER=1, Y_CENTER=2, WIDTH=3, HEIGHT=4 }. Eyeball it in
#     the editor before wiring SIGN_CAL_K ranging onto it.
#   * Whether V3 HARDWARE answers read_ultrasonic remains a mat question.
#
# Older provenance: signatures were read from the extensions' TypeScript SOURCE on
# GitHub (URLs below). Lines still marked `# INFERRED` are the mechanical
# camelCase->snake_case conversion of a real TS name -- now backed by the observed
# conversion rule above, but not individually sighted.
#
# Sources:
#   https://github.com/DFRobot/pxt-DFRobot_MaqueenPlus_v20  (maqueenPlusV2.ts)
#   https://github.com/DFRobot/pxt-DFRobot_HuskyLens        (huskylens.ts, README)
#   https://wiki.dfrobot.com/SKU_MBT0050_Maqueen_Plus_V3
#   This browser's MakeCode IndexedDB workspace (__pxt_idb_workspace_microbit_v9),
#   projects of 2026-07-24, recovered 2026-07-26.

# ============================================================================
# CRITICAL: THE EXTENSION IS NAMED "V2", NOT "V3"
# ============================================================================
# DFRobot's own wiki: "Maqueen Plus V3 and Maqueen Plus V2 use the same library,
# and to ensure that the link does not change, the name of the library is still V2,
# but all the functions of V3 have been integrated."
#
# So searching MakeCode's extension dialog for "Maqueen Plus V3" may find nothing,
# or worse, find the OLD pre-Plus Maqueen extension whose motor API differs.
#
# Add it by URL instead, which is unambiguous:
#     https://github.com/DFRobot/pxt-DFRobot_MaqueenPlus_v20
#
# The namespace in code is:  maqueenPlusV2
# HuskyLens extension URL:   https://github.com/DFRobot/pxt-DFRobot_HuskyLens
# HuskyLens namespace:       huskylens

# ============================================================================
# MAQUEEN PLUS V2/V3  --  namespace maqueenPlusV2
# ============================================================================

# --- setup: MUST be called once at boot ---------------------------------------
# TS:  export function I2CInit(): void
maqueenPlusV2.i2c_init()                                             # INFERRED

# --- motors -------------------------------------------------------------------
# TS:  export function controlMotor(emotor: MyEnumMotor, edir: MyEnumDir,
#                                   speed: number): void   // speed.min=0 max=255
# TS:  export function controlMotorStop(emotor: MyEnumMotor): void
#
# NOTE THE SHAPE: speed is 0..255 UNSIGNED, and direction is a SEPARATE enum.
# There is no signed -255..255 form. hal_motors() must split sign from magnitude.
maqueenPlusV2.control_motor(maqueenPlusV2.MyEnumMotor.ALL_MOTOR,      # INFERRED
                            maqueenPlusV2.MyEnumDir.FORWARD, 100)
maqueenPlusV2.control_motor_stop(maqueenPlusV2.MyEnumMotor.ALL_MOTOR) # INFERRED
#
# enum MyEnumMotor  { LeftMotor, RightMotor, AllMotor }
# enum MyEnumDir    { Forward, Backward }
#
# DFRobot wiki warns: speed is PWM 0..255, and below ~30 the motors do not have
# enough torque to move the car. Treat 30 as the practical floor, not 0.

# --- line sensors -------------------------------------------------------------
# TS:  export function readLineSensorState(eline: MyEnumLineSensor): number
# TS:  export function readLineSensorData(eline: MyEnumLineSensor): number
#
# THERE ARE FIVE SENSORS, NOT FOUR:
# enum MyEnumLineSensor { SensorL2, SensorL1, SensorM, SensorR1, SensorR2 }
#
# ...State() gives the thresholded 0/1. ...Data() gives the raw analog value,
# which is what we need to tell a BLUE bar apart from a BLACK line.
maqueenPlusV2.read_line_sensor_state(maqueenPlusV2.MyEnumLineSensor.SENSOR_M)   # INFERRED
maqueenPlusV2.read_line_sensor_data(maqueenPlusV2.MyEnumLineSensor.SENSOR_M)    # INFERRED

# --- built-in line following and intersection detection -----------------------
# These are firmware-side on the Maqueen and were NOT in the original design.
# See the note in hal_contract.md -- they may replace our hand-rolled follower.
# TS:  export function patrolling(patrol: Patrolling): void
# TS:  export function setPatrolSpeed(speed: number): void
# TS:  export function intersectionDetecting(): number
# TS:  export function setIntersectionRunMode(mode: Intersection): void
maqueenPlusV2.patrolling(maqueenPlusV2.Patrolling.ON)                # INFERRED
maqueenPlusV2.set_patrol_speed(60)                                   # INFERRED
maqueenPlusV2.intersection_detecting()                               # INFERRED
maqueenPlusV2.set_intersection_run_mode(maqueenPlusV2.Intersection.STRAIGHT)  # INFERRED
#
# enum Intersection { Left = 1, Right = 2, Straight = 3, Stop = 4 }
# enum Patrolling   { ON = 1, OFF = 2 }

# --- ultrasonic ---------------------------------------------------------------
# TS:  export function readUltrasonic(trig: DigitalPin, echo: DigitalPin): number
# Pins P13 (trig) / P14 (echo) per the extension's own README example.
maqueenPlusV2.read_ultrasonic(DigitalPin.P13, DigitalPin.P14)        # INFERRED

# --- speed feedback  (NOTE: there is no raw-encoder-tick function) ------------
# TS:  export function readRealTimeSpeed(type: DirectionType2): number
# enum DirectionType2 { Left = 1, Right = 2 }
maqueenPlusV2.read_real_time_speed(maqueenPlusV2.DirectionType2.LEFT)  # INFERRED

# --- RGB / car lights ---------------------------------------------------------
# TS:  export function setRgblLed(type: DirectionType, rgb: CarLightColors): void
# enum DirectionType   { Left = 1, Right = 2, All = 3 }
# enum CarLightColors  { Black=0, Red=1, Green=2, Yellow=3, Blue=4,
#                        Purple=5, Cyan=6, White=7 }
# This is the simple fixed-palette path. There is also a full NeoPixel-style API
# (rgb / setIndexColor / showColor / setBrightness) taking 0..255 per channel.
maqueenPlusV2.set_rgbl_led(maqueenPlusV2.DirectionType.ALL,          # INFERRED
                           maqueenPlusV2.CarLightColors.BLUE)

# ============================================================================
# HUSKYLENS  --  namespace huskylens
# ============================================================================
# TS:  export function initI2c(): void
# TS:  export function initMode(mode: protocolAlgorithm): void
# TS:  export function request(): void
# TS:  export function isLearned(id: number): boolean
# TS:  export function isAppear(id: number, Ht: HUSKYLENSResultType_t): boolean
# TS:  export function getIds(): number
# TS:  export function countBlocks(id: number): number
huskylens.init_i2c()                                                 # OBSERVED
huskylens.init_mode(protocolAlgorithm.ALGORITHM_TAG_RECOGNITION)     # OBSERVED
huskylens.request()                                                  # OBSERVED
huskylens.is_appear(1, HUSKYLENSResultType_t.HUSKYLENS_RESULT_BLOCK) # OBSERVED
huskylens.get_ids()                                                  # INFERRED

# --- box geometry (for stop-sign width -> distance ranging) -------------------
# TS:  export function readeBox(id: number, number1: Content1): number
#      (yes, "readeBox" -- DFRobot's typo, in the README example too)
# TS:  export function readBox_s(data: Content3): number      // centre box
# TS:  export function readBox_ss(index: number, data: Content3): number
# enum Content1 { xCenter = 1, yCenter = 2, width = 3, height = 4 }
huskylens.reade_box(1, Content1.WIDTH)                               # INFERRED (by observed rule)
huskylens.reade_box(1, Content1.X_CENTER)                            # INFERRED (by observed rule)
#
# enum protocolAlgorithm {
#     ALGORITHM_FACE_RECOGNITION = 0, ALGORITHM_OBJECT_TRACKING = 1,
#     ALGORITHM_OBJECT_RECOGNITION = 2, ALGORITHM_LINE_TRACKING = 3,
#     ALGORITHM_COLOR_RECOGNITION = 4, ALGORITHM_TAG_RECOGNITION = 5, ... }
# enum HUSKYLENSResultType_t { HUSKYLENSResultBlock = 1, HUSKYLENSResultArrow = 2 }
#
# USAGE ORDER MATTERS: request() latches a frame; is_appear()/get_ids() then read
# that latched frame. Calling a reader without a preceding request() returns stale
# data. There is no "nothing recognized" sentinel documented -- guard with
# is_appear() BEFORE trusting get_ids(), rather than testing get_ids() against 0.

# ============================================================================
# CORE MICRO:BIT  --  stable, documented, not vendor extensions
# ============================================================================
basic.show_string("A")
basic.show_number(7)
basic.show_icon(IconNames.YES)
basic.show_icon(IconNames.NO)
basic.clear_screen()
# Individual pixel, (x, y) with 0,0 at top-left. Core micro:bit, in every version
# of MakeCode; used only by the line-sensor self-test, which draws the five
# sensors as five columns.
led.plot(0, 2)
input.running_time()
input.button_is_pressed(Button.A)
radio.set_group(1)
radio.send_number(0)
# radio.on_received_number(handler)   -- event-driven, needs a module-level buffer

# ============================================================================
# STILL NEEDS EDITOR CONFIRMATION  (the 4 things source code cannot tell us)
# ============================================================================
# 1. The snake_case spellings above. Drag ONE motor block and ONE line-sensor
#    block into MakeCode, flip to Python, and confirm the exact text.
# 2. Whether V3 hardware actually populates all five line sensors, or whether the
#    outer two (SensorL2 / SensorR2) read constant on this board.
# 3. Raw ...Data() values for BLACK line vs WHITE mat vs BLUE bar. If blue does not
#    separate from black, intersection detection needs a different mechanism.
# 4. Whether firmware patrolling()/intersectionDetecting() is good enough to
#    replace our hand-rolled follower, or fights it.
#
# CAPTURE PROCEDURE: makecode.microbit.org -> New Project -> gear -> Extensions ->
# paste the two GitHub URLs above -> drag one of each block onto the canvas ->
# switch the top dropdown from Blocks to Python -> copy the whole editor contents
# and replace the INFERRED lines above with what you actually see.
