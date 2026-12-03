
# ==========================================
# HARDWARE CONFIGURATION (JETSON + ZED 2i)
# ==========================================

ENVIRONMENT = "hardware"

# ZED 2i: left rectified RGB camera
CAMERA_IMAGE_TOPIC = None
CAMERA_INFO_TOPIC = None

# To be filled after checking the ZED ROS 2 topics
IMAGE_WIDTH = None
IMAGE_HEIGHT = None

# Will be obtained from the ZED CameraInfo topic
FX = None
FY = None
CX = None
CY = None
DISTORTION = None

# Physical camera mounting extrinsics relative to drone body
CAMERA_TRANSLATION_BODY_M = None
CAMERA_ROTATION_BODY = None

# Electromagnet mounting extrinsics relative to drone body
EM_TRANSLATION_BODY_M = None
EM_ROTATION_BODY = None

# ArUco
ARUCO_DICTIONARY = "DICT_4X4_50"
START_MARKER_ID = 0
DESTINATION_MARKER_ID = 1
MARKER_SIZE_M = 0.20

# Target object
CUBE_SIZE_M = None
CUBE_HEIGHT_M = None

# PX4 topics: verify on the hardware setup
PX4_LOCAL_POSITION_TOPIC = None
PX4_ATTITUDE_TOPIC = None

MAX_POSE_AGE_S = 0.5
INITIAL_HOVER_HEIGHT_M = 3.0
