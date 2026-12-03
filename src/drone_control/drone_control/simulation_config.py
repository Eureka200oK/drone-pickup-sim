
# ==========================================
# SIMULATION CONFIGURATION (PX4 + GAZEBO)
# ==========================================

ENVIRONMENT = "simulation"

# Camera
CAMERA_IMAGE_TOPIC = "/camera/image_raw"
CAMERA_INFO_TOPIC = "/camera/camera_info"

IMAGE_WIDTH = 1280
IMAGE_HEIGHT = 960

# Camera mounting orientation
# Current simulation assumes a downward-facing camera
CAMERA_YAW_DEG = 0.0
CAMERA_TILT_DEG = 0.0

# Camera intrinsics (also received from CameraInfo at runtime)
FX = 539.9363327
FY = 539.9363708
CX = 640.0
CY = 480.0
DISTORTION = [0.0, 0.0, 0.0, 0.0]

# ArUco
ARUCO_DICTIONARY = "DICT_4X4_50"
START_MARKER_ID = 0
DESTINATION_MARKER_ID = 1
MARKER_SIZE_M = 0.20

# Target object
CUBE_SIZE_M = 0.10
CUBE_HEIGHT_M = 0.10

# PX4 topics
PX4_LOCAL_POSITION_TOPIC = "/fmu/out/vehicle_local_position_v1"
PX4_ATTITUDE_TOPIC = "/fmu/out/vehicle_attitude"

# Navigation
MAX_POSE_AGE_S = 0.5
INITIAL_HOVER_HEIGHT_M = 3.0
