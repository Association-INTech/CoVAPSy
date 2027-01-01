CRASH_MARGIN = 0.01 # m, the crash limits below were calibrated with this value
CRASH_COOLDOWN = 1.0 # s, minimal time between the end of a maneuver and the next one
CRASH_MAX_DURATION = 4.0 # s, must be longer than the longest maneuver (2.4 s)
TOF_REAR_STOP = 9
BACK_SPEED = -500 # mm/s
FORWARD_SPEED = 500 # mm/s

# Lidar
LIDAR_N_RAYS = 1081 # maybe 1080

# Crash confirmation
CRASH_DETECTION_PERIOD = 0.05 # s
CRASH_CONSECUTIVE_DETECTIONS = 3 # number of consecutive detections needed to declare a crash
CRASH_STALL_SPEED = 200 # mm/s, measured speed under which the car is considered stuck

# Car geometry
LIDAR_X = 0.195
BOX_CENTER_X = 0.1275
BOX_HALF_LENGTH = 0.395 / 2
BOX_HALF_WIDTH = 0.186 / 2
BOX_REAR_X  = BOX_CENTER_X - BOX_HALF_LENGTH
BOX_FRONT_X = BOX_CENTER_X + BOX_HALF_LENGTH
X_WHEELS = LIDAR_X + 0.03
ZONE_FRONT_HALF_WIDTH = 0.06

CAMERA_X = 0.1
CAMERA_HFOV = 1.085594794740473
CAMERA_COLOR_THRESHOLD = 20
CAMERA_BOTTOM_ROWS = 10
CAMERA_TOUCH_COLUMN_RATIO = 0.8
CALIBRATION_LIDAR_WAIT = 5.0

# Crash detection
LIMIT_CRASH_RATIO_ZONE0 = 0.38 # right side
LIMIT_CRASH_RATIO_ZONE4 = 0.38 # left side
LIMIT_CRASH_SCORE_FRONT = 0.50 # z1 + z2 + z3
LIMIT_CRASH_BALANCE = 0.39 # z3 - z1, to choose between zones 1, 2 and 3

# Maneuvers
CRASH_PAUSE_TIME = 0.2 # s, car stopped while the wheels turn

# ZONE0 and ZONE4
CRASH_SIDE_STEER_TIME = 0.6 # s, forward, away from the wall
CRASH_SIDE_REALIGN_TIME = 0.4 # s, forward, back parallel to the wall

# ZONE1 and ZONE3
CRASH_CORNER_STRAIGHT_TIME = 0.3 # s, straight reverse
CRASH_CORNER_BACK_TIME = 0.6 # s, reverse while turning
CRASH_CORNER_REALIGN_TIME = 0.5 # s, forward

# ZONE2
CRASH_FRONT_BACK_TIME = 1.2 # s, reverse while turning
CRASH_FRONT_REALIGN_TIME = 0.8 # s, forward