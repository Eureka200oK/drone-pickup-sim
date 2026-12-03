# ==========================================
# HARDWARE CONFIGURATION (JETSON + ZED 2i + CUBE ORANGE)
# ==========================================
#
# Body frame is PX4 FRD, origin at the flight controller:
#   x = forward, y = right, z = DOWN   (so "below the FC" is positive z)
# Items marked CONFIRM / VERIFY should be checked on the real vehicle.

ENVIRONMENT = "hardware"

# ------------------------------------------
# Camera: ZED 2i, left rectified RGB image
# ------------------------------------------
# VERIFY with: ros2 topic list | grep zed
CAMERA_IMAGE_TOPIC = "/zed/zed_node/left/image_rect_color"
CAMERA_INFO_TOPIC = "/zed/zed_node/left/camera_info"

# Placeholders (HD720). The live CameraInfo message overwrites the
# intrinsics at runtime, so these only need to be roughly right.
IMAGE_WIDTH = 1280
IMAGE_HEIGHT = 720
FX = 530.0
FY = 530.0
CX = 640.0
CY = 360.0
DISTORTION = [0.0, 0.0, 0.0, 0.0]   # rectified image

# ------------------------------------------
# Camera mounting (extrinsics, relative to the flight controller)
# ------------------------------------------
# Measured to the middle of the camera body: 6 cm behind, 13.2 cm right,
# 6 cm below the FC. The ZED 2i left lens is 6 cm to the left of the body
# middle (12 cm baseline), so the left-lens optical centre is 7.2 cm right.
# CONFIRM: the camera's long side runs left-right on the drone.
CAMERA_TRANSLATION_BODY_M = [-0.06, 0.132 - 0.06, 0.06]   # [x fwd, y right, z down]

# Camera looks straight down. Yaw 0 = the TOP of the image points to the
# drone's front. VERIFY by holding a hand in front of the drone's nose:
# it should appear at the top of the image. If not, set 90 / 180 / -90.
CAMERA_YAW_DEG = 0.0
CAMERA_TILT_DEG = 0.0

# ------------------------------------------
# Electromagnet mounting (relative to the flight controller)
# ------------------------------------------
# Centred front-to-back, 10.7 cm to the LEFT, 12 cm below.
EM_TRANSLATION_BODY_M = [0.0, -0.107, 0.12]        # [x fwd, y right, z down]

# Extra gap kept between the magnet face and the cube top at pickup.
EM_CONTACT_MARGIN_M = 0.02

# ------------------------------------------
# ArUco
# ------------------------------------------
ARUCO_DICTIONARY = "DICT_4X4_50"
START_MARKER_ID = 0
DESTINATION_MARKER_ID = 1
MARKER_SIZE_M = 0.20      # printed black square side (without white margin)

# ------------------------------------------
# Target object (13 x 10 x 14 cm, steel top surface)
# ------------------------------------------
# CONFIRM: 14 cm is the vertical dimension, so the top face is 13 x 10 cm.
CUBE_HEIGHT_M = 0.14
# Mean width of the top face; only used for a logged depth estimate.
CUBE_SIZE_M = 0.115

# Body (flight-controller) height above the ground at which the magnet
# face sits just above the cube top. Use as min_height_m.
PICKUP_BODY_HEIGHT_M = CUBE_HEIGHT_M + EM_TRANSLATION_BODY_M[2] + EM_CONTACT_MARGIN_M

# ------------------------------------------
# PX4 topics (VERIFY with: ros2 topic list | grep fmu)
# ------------------------------------------
PX4_LOCAL_POSITION_TOPIC = "/fmu/out/vehicle_local_position_v1"
PX4_ATTITUDE_TOPIC = "/fmu/out/vehicle_attitude"

# ------------------------------------------
# Navigation
# ------------------------------------------
MAX_POSE_AGE_S = 0.5
INITIAL_HOVER_HEIGHT_M = 3.0