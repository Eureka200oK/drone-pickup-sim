
# ==========================================
# VISION CONFIGURATION
# ==========================================

# Camera configuration
IMAGE_WIDTH = 1280
IMAGE_HEIGHT = 960

# Camera intrinsic parameters
FX = 539.9363327
FY = 539.9363708
CX = 640.0
CY = 480.0

# Camera distortion coefficients
DISTORTION = [0.0, 0.0, 0.0, 0.0]

# ArUco configuration
ARUCO_DICTIONARY = "DICT_4X4_50"

START_MARKER_ID = 0
DESTINATION_MARKER_ID = 1

# Physical black-and-white marker size (metres)
MARKER_SIZE_M = 0.20

# Camera topics
CAMERA_IMAGE_TOPIC = "/camera/image_raw"
CAMERA_INFO_TOPIC = "/camera/camera_info"
