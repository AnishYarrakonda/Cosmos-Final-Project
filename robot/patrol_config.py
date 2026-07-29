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
#
# FOUR SWITCHES TURN OFF ANYTHING THAT HAS NOT BEEN SEEN WORKING. If the car
# misbehaves on the mat, reach for these before reading code:
#
#     ENABLE_TURNS = 0        stop pivoting at junctions; just follow the road
#     ENABLE_ULTRASONIC = 0   ignore the forward distance sensor entirely
#     USE_CAMERA_RANGING = 0  stop bluntly at a red sign instead of braking to it
#     DEBUG_SPEED_SERIAL = 0  silence the serial log
# ============================================================================


# ---- M1: line following ----------------------------------------------------

# THE MEASURED BLUE/WHITE SPLIT. A raw analog line-sensor reading above this is
# the white road; below it is one of the mat's blue grid marks. This is the same
# constant as config/mat_config.json and robot/rules.py, and the pursuit stack's
# hal.py reads the mat in exactly this way.
#
# It is the one number in this file with a claim to having been measured on the
# real mat. If the car cannot hold the line, re-measure THIS before touching
# anything else: park a cop with a sensor over plain road, read the raw value,
# repeat over a blue mark, and put the threshold between them.
WHITE_MIN = 3333

# 60 is the PWM the known-good mat program actually drove at. Anything above it
# is untested; the previous 100 was a guess and is not worth the risk.
BASE_SPEED = 60
LINE_MIN_SPEED = 30
LINE_MAX_SPEED = 60

# A correction reverses the inside wheel at drive_speed * NUM / DEN, and a lost
# line searches in place at drive_speed * SEARCH_NUM / SEARCH_DEN. Both ratios
# are the working mat program's (20/60 and 45/60), expressed so that the M4
# speed controller can still scale the whole follower down.
LINE_CORRECTION_NUMERATOR = 1
LINE_CORRECTION_DENOMINATOR = 3
LINE_SEARCH_NUMERATOR = 3
LINE_SEARCH_DENOMINATOR = 4

# A blue grid mark is narrow. When all sensors briefly see blue, keep going
# straight through it instead of declaring the white road lost.
BLUE_CROSS_MS = 260


# ---- M3: stop sign ---------------------------------------------------------

# Creep speed used to pull into a junction and to leave one.
APPROACH_SPEED = 70

RED_ID = 1
RED_CONFIRM_FRAMES = 2

# One sign arms one stop. It cannot fire again until the camera has reported
# this many consecutive clear frames, which is what stops the car serving the
# same sign twice while it is still in view.
RED_CLEAR_FRAMES = 4

# 1 = use the camera's block width to range the sign and brake on a v^2/2a
# profile. 0 = a confirmed red simply stops the car.
#
# LEAVE THIS AT 0 UNTIL SIGN_K_CM_PX HAS BEEN CALIBRATED. An uncalibrated
# constant fed into a braking profile is noise shaped like control: it will
# brake at the wrong distance and look worse than stopping bluntly. The
# four-point procedure is in docs/patrol_milestones.md.
USE_CAMERA_RANGING = 0

# With ranging OFF, this is what decides where the car stops: the red block's
# width in pixels. The camera sees the sign long before the car reaches it, so
# "any confirmed red" would stop it far too early -- a wide block means a close
# sign.
#
# TUNE THIS BY EYE, no arithmetic needed: put the cop's front bumper on the
# stop line, look at the HuskyLens screen, and read the width of the box it
# draws round the sign. Use that number. Lower it to stop further back.
STOP_WIDTH_PX = 70

# The width at which the car starts SLOWING for that sign, rather than stopping
# at it. The camera picks a sign up from across the mat, so without this the
# car would crawl the whole way in. Roughly half of STOP_WIDTH_PX is a sensible
# start: raise it to approach faster, lower it for a gentler stop.
STOP_SLOW_WIDTH_PX = 40

# Camera ranging: distance_cm = SIGN_K_CM_PX / red block width_px.
# UNCALIBRATED -- mirrors the project's provisional 320 inch-pixel figure.
# Only consulted when USE_CAMERA_RANGING = 1.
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

# One dropped frame -- a glare, a bad angle -- must not reset the run of
# sightings that is about to arm the zone. The streak only resets after this
# many consecutive frames with no sign at all.
SPEED_SIGN_CLEAR_FRAMES = 3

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

# 38 is the smallest PWM the motors respond to at all. The ceiling matches
# BASE_SPEED: the follower clamps to it anyway, and letting the controller wind
# up above a speed the line follower cannot hold just costs recovery time.
SPEED_PWM_MIN = 38
SPEED_PWM_MAX = 60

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

# Once a partner HAS been heard and then goes quiet, this cop is at its
# blindest, so it must not keep running at the full posted limit. Cap it here
# until the radio recovers. A cop that has never heard a partner -- a one-cop
# test -- is unaffected and runs normally.
RADIO_FAILSAFE_CM_S = 8

# Hard ultrasonic stop, on every track including the inner spokes. This is a
# safety net, not gap keeping -- it is below GAP_STOP_CM and should never fire
# during a healthy run.
ESTOP_CM = 8

# 1 = consult the forward ultrasonic at all. Whether the V3 hardware answers
# read_ultrasonic has never been confirmed on this robot, and a sensor that
# returns a small bogus number pins the car at zero speed with clear road
# ahead. IF A COP STALLS FOR NO VISIBLE REASON, SET THIS TO 0 FIRST: gap
# keeping falls back to radio-only, which is already the primary path.
ENABLE_ULTRASONIC = 1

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

# 1 = detect junctions and execute pivots -- the full M1/M5 route. 0 = the car
# never treats a broad white bar as a junction and simply follows the road,
# exactly as the known-good mat program does.
#
# THIS IS THE DEMO-DAY FALLBACK. The turning and right-of-way layer is the
# largest block of code here that has never driven. At 0 the car still does M2
# gap keeping, M3 stop signs and M4 speed zones; only the inner-track route and
# the centre transaction are given up. Flip it rather than debugging on the
# clock.
ENABLE_TURNS = 1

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
