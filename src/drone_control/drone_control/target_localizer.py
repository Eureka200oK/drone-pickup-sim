import math
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import (QoSProfile, ReliabilityPolicy, DurabilityPolicy,
                       HistoryPolicy, qos_profile_sensor_data)
from sensor_msgs.msg import CameraInfo
from geometry_msgs.msg import PointStamped
from vision_msgs.msg import Detection2DArray
from drone_control.config_loader import CONFIG
from px4_msgs.msg import VehicleLocalPosition, VehicleAttitude


def quat_to_matrix(w, x, y, z):
    """Rotation matrix for a unit quaternion (w, x, y, z)."""
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w),     2 * (x * z + y * w)],
        [2 * (x * y + z * w),     1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w),     2 * (y * z + x * w),     1 - 2 * (x * x + y * y)],
    ])


class TargetLocalizer(Node):
    def __init__(self):
        super().__init__('target_localizer')
        self.declare_parameter('cube_size_m', CONFIG.CUBE_SIZE_M)
        self.declare_parameter('cube_height_m', CONFIG.CUBE_HEIGHT_M)
        self.declare_parameter('cam_yaw_deg', CONFIG.CAMERA_YAW_DEG)
        self.declare_parameter('cam_tilt_deg', CONFIG.CAMERA_TILT_DEG)
        self.declare_parameter('max_pose_age_s', CONFIG.MAX_POSE_AGE_S)
        # Camera optical centre relative to the PX4 body origin (FRD:
        # forward, right, down). Must match camera_tf_broadcaster; the
        # simulation config has no entry, so it keeps 0.10 m above body.
        self.declare_parameter(
            'cam_offset_body_m',
            [float(v) for v in getattr(
                CONFIG, 'CAMERA_TRANSLATION_BODY_M', [0.0, 0.0, -0.10]
            )]
        )

        px4_qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             history=HistoryPolicy.KEEP_LAST, depth=1)
        self.K = None
        self.pos = None
        self.pos_t = None
        self.R_nb = None
        self.att_t = None

        self.create_subscription(
            CameraInfo,
            CONFIG.CAMERA_INFO_TOPIC,
            self.on_info,
            qos_profile_sensor_data
        )

        self.create_subscription(
            VehicleLocalPosition,
            CONFIG.PX4_LOCAL_POSITION_TOPIC,
            self.on_pos,
            px4_qos
        )

        self.create_subscription(
            VehicleAttitude,
            CONFIG.PX4_ATTITUDE_TOPIC,
            self.on_att,
            px4_qos
        )
        self.create_subscription(Detection2DArray, '/vision/detections', self.on_det, 10)
        self.pub = self.create_publisher(PointStamped, '/target/position_ned', 10)

    def on_info(self, msg):
        self.K = (msg.k[0], msg.k[4], msg.k[2], msg.k[5])   # fx, fy, cx, cy

    def on_pos(self, msg):
        if msg.xy_valid and msg.z_valid:
            self.pos = np.array([msg.x, msg.y, msg.z])       # north, east, down
            self.pos_t = self.get_clock().now()

    def on_att(self, msg):
        w, x, y, z = msg.q                                   # body FRD -> NED
        self.R_nb = quat_to_matrix(w, x, y, z)
        self.att_t = self.get_clock().now()

    def age(self, t):
        return (self.get_clock().now() - t).nanoseconds * 1e-9

    def on_det(self, msg):
        if not msg.detections or self.K is None or self.pos is None or self.R_nb is None:
            return
        max_age = self.get_parameter('max_pose_age_s').value
        if self.age(self.pos_t) > max_age or self.age(self.att_t) > max_age:
            return                                           # stale drone data

        fx, fy, cx, cy = self.K
        det = msg.detections[0]
        u = det.bbox.center.position.x
        v = det.bbox.center.position.y
        size_px = 0.5 * (det.bbox.size_x + det.bbox.size_y)

        # Ray in the base camera frame: looks down, image-up = forward, image-right = right.
        ray = np.array([-(v - cy) / fy, (u - cx) / fx, 1.0])
        yaw = math.radians(self.get_parameter('cam_yaw_deg').value)
        tilt = math.radians(self.get_parameter('cam_tilt_deg').value)
        Rz = np.array([[math.cos(yaw), -math.sin(yaw), 0],
                       [math.sin(yaw),  math.cos(yaw), 0],
                       [0, 0, 1]])
        Ry = np.array([[math.cos(tilt), 0, math.sin(tilt)],
                       [0, 1, 0],
                       [-math.sin(tilt), 0, math.cos(tilt)]])
        ray_ned = self.R_nb @ (Ry @ (Rz @ ray))

        # The ray starts at the camera, not at the flight controller.
        cam_offset = np.array(
            self.get_parameter('cam_offset_body_m').value, dtype=float
        )
        origin = self.pos + self.R_nb @ cam_offset

        top_down = -self.get_parameter('cube_height_m').value  # top face, NED down (ground = 0)
        if ray_ned[2] <= 1e-6:
            return                                           # ray never reaches the ground
        t = (top_down - origin[2]) / ray_ned[2]
        if t <= 0:
            return
        target = origin + t * ray_ned

        out = PointStamped()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = 'ned'
        out.point.x, out.point.y, out.point.z = float(target[0]), float(target[1]), float(target[2])
        self.pub.publish(out)

        depth_alt = top_down - origin[2]                     # from the camera's height
        depth_size = fx * self.get_parameter('cube_size_m').value / max(size_px, 1.0)
        self.get_logger().info(
            f'target N={target[0]:.2f} E={target[1]:.2f} D={target[2]:.2f} | '
            f'depth(alt)={depth_alt:.2f} depth(size)={depth_size:.2f}',
            throttle_duration_sec=1.0)


def main():
    rclpy.init()
    rclpy.spin(TargetLocalizer())