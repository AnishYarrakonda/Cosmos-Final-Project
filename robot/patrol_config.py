# ============================================================================
# TUNING FOR THE STANDALONE M1-M5 MILESTONE PATROL.
#
# THIS IS THE ONLY FILE YOU NEED TO EDIT TO RETUNE THE ROBOT.
#
# It is concatenated ahead of patrol_main.py by robot/build.py, so every name
# here is already defined by the time the program runs. patrol_main.py holds
# the logic and the measured mat topology; this file holds the numbers.
#
# After changing anything here:
#
#     python3 robot/build.py
#
# then paste robot/build/patrol.py into MakeCode and reflash both cops.
#
# Values marked UNCALIBRATED are reasoned starting points, not measurements.
# They are expected to need a pass on the real mat.
# ============================================================================


# ---- M1: line following ----------------------------------------------------

# Slightly below the previous 120: still substantially faster than the original
# 60, but leaves enough sensor updates to hold the tight loop curves.
BASE_SPEED = 100

# The working tutorial uses 80 on the outside wheel and 30 on the inside wheel.
# Keep the same 3/8 ratio when the speed-limit controller requests a lower PWM.
LINE_MIN_SPEED = 35
LINE_MAX_SPEED = 80
LINE_SOFT_NUMERATOR = 3
LINE_SOFT_DENOMINATOR = 8

# A blue grid mark is narrow. When both sensors briefly see blue, keep going
# straight through it instead of declaring the white road lost.
BLUE_CROSS_MS = 260

# If blue lasts longer, search in the direction where white was last seen.
SEARCH_SPEED = 35


# ---- M3: stop sign ---------------------------------------------------------

# Stop approaches are distance/braking based rather than a fixed delay.
APPROACH_SPEED = 70
APPROACH_SEARCH_SPEED = 32
APPROACH_MAX_SPEED = 85

RED_ID = 1
RED_CONFIRM_FRAMES = 2
RED_CLEAR_FRAMES = 4

# Camera ranging: distance_cm = SIGN_K_CM_PX / red block width_px.
# UNCALIBRATED -- mirrors the project's provisional 320 inch-pixel figure.
# docs/patrol_milestones.md has the four-point measurement procedure. The
# braking controller is implemented, but this constant is what decides whether
# the bumper actually stops in the graded zone.
SIGN_K_CM_PX = 813
STOP_TARGET_CM = 20
BRAKE_DECEL_CM_S2 = 25

# How long the car sits at the line before right-of-way is even considered.
MIN_STOP_HOLD_MS = 2000


# ---- M4: posted speed limit ------------------------------------------------
#
# The HuskyLens runs ONE algorithm at a time, so the speed-limit sign shares
# COLOR_RECOGNITION with the stop sign and is told apart by learned colour ID:
#
#     colour ID 1 = red STOP sign
#     colour ID 2 = speed-limit sign
#
# ID 2 must not be red (that is ID 1), not white (that is the road), and NOT
# BLUE -- the mat's blue grid marks are in the camera's view and would arm the
# zone by accident. Use a saturated green or orange.
#
# Behaviour: SPEED_SIGN_CONFIRM_FRAMES consecutive sightings arm the zone. For
# the next SPEED_ZONE_MS the posted limit is multiplied by SPEED_ZONE_LAMBDA.
# The timer runs from the FIRST sighting -- seeing the same sign again while
# the zone is live does not extend it. When it expires, the sign cannot re-arm
# for SPEED_ZONE_COOLDOWN_MS, which is what stops the sign still sitting in
# frame from immediately re-triggering.

SPEED_SIGN_ID = 2
SPEED_SIGN_CONFIRM_FRAMES = 2

# The coefficient. 0.5 = half speed.
SPEED_ZONE_LAMBDA = 0.5

# T -- how long the zone lasts after the first confirmed sighting.
SPEED_ZONE_MS = 6000

# Re-arm lockout once the zone expires. Long enough that the car has driven
# well clear of the sign that armed it.
SPEED_ZONE_COOLDOWN_MS = 10000

# Floor, in cm/s. SPEED_PWM_MIN is the smallest PWM the motors respond to at
# all, so lambda must not be allowed to command a speed below what the wheels
# can physically deliver -- the car would stall instead of slowing.
SPEED_ZONE_MIN_CM_S = 5

# Posted limits and the closed-loop wheel-speed controller. The controller
# regulates on the encoder reading, which is what M4 asks for.
# UNCALIBRATED.
NORMAL_LIMIT_CM_S = 14
SLOW_LIMIT_CM_S = 8
STOP_APPROACH_CM_S = 6
SPEED_KP_PWM = 2.5
SPEED_PWM_MIN = 38
SPEED_PWM_MAX = 110

# 1 = print "target vs measured" to the serial console once per odometry poll.
# This is the evidence that the encoder speed actually halves inside a zone.
# Set to 0 for the graded run if the serial traffic is a distraction.
DEBUG_SPEED_SERIAL = 1

# How often the camera is asked for a frame. One request serves both sign IDs.
HUSKY_POLL_MS = 300


# ---- M2: gap keeping -------------------------------------------------------
#
# The gap to the car ahead comes from the RADIO first: both cops broadcast
# their graph position, which works around corners and through the cusps where
# the ultrasonic sees nothing. The forward ultrasonic can only ever make the
# gap estimate SMALLER, so a sensor dropout degrades to radio-only rather than
# to a collision.
#
# The controller is proportional and centred on GAP_TARGET_CM: at exactly the
# target gap it commands the same speed as the car ahead, so the spacing holds
# instead of hunting.

GAP_TARGET_CM = 35
GAP_TOLERANCE_CM = 5
GAP_STOP_CM = 30
GAP_SENSOR_MAX_CM = 80

# cm/s of speed change per cm of gap error. Raise it to close a gap faster,
# lower it if the follower surges. UNCALIBRATED.
GAP_KP_CM_S_PER_CM = 0.6

# Hard ultrasonic stop, on every track including the inner spokes. This is a
# safety net, not gap keeping -- it is below GAP_STOP_CM and should never fire
# during a healthy run.
ESTOP_CM = 8

DISTANCE_POLL_MS = 80


# ---- M5: centre intersection transaction -----------------------------------

RADIO_GROUP = 23
BROADCAST_MS = 200
RADIO_STALE_MS = 5000
SOLO_START_TIMEOUT_MS = 2000

# Right-of-way is first-to-stop-goes-first. Each cop stamps one fixed
# mission-relative arrival tick when it reaches the line; the earlier tick has
# priority, and arrivals within ARRIVAL_TIE_TOKENS resolve to the lower cop ID
# so both cars always reach the same answer.
ARRIVAL_TOKEN_MS = 100
ARRIVAL_TIE_TOKENS = 3

# Bounded patience. Every reason to hold at the line expires after this, so a
# partner that dies mid-transaction cannot leave a cop parked in the junction
# for the rest of the run. UNCALIBRATED.
MAX_YIELD_MS = 8000

# How far the body must travel out of the junction before the crossing cop
# stops broadcasting CENTRE OCCUPIED.
CENTRE_CLEAR_CM = 15


# ---- Intersection detection and turning ------------------------------------

# An intersection is a broad white bar under at least four of the five
# sensors. Multiple frames reject a one-sample reflection.
INTERSECTION_WHITE_COUNT = 4
INTERSECTION_CONFIRM_FRAMES = 3
MIN_JUNCTION_GAP_CM = 15
MIN_JUNCTION_REARM_MS = 1500

# The front sensor bar reaches a crossing before the wheel axle. Move the axle
# into the intersection before pivoting, then rotate through blue and stop only
# after the middle sensor reacquires the selected white branch.
INTERSECTION_ENTRY_SPEED = 65
INTERSECTION_CENTER_MS = 450
TURN_SPEED = 42
MIN_TURN_MS = 180
MAX_TURN_MS = 3000
TURN_ROAD_CONFIRM = 3
TURN_SETTLE_MS = 100
JUNCTION_CLEAR_MS = 180


# ---- Odometry --------------------------------------------------------------

ODOM_POLL_MS = 250
