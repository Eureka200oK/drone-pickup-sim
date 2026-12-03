import math

import numpy as np
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TransformStamped
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster

from drone_control.config_loader import CONFIG


def matrix_to_quaternion(R):
    """Rotation matrix -> unit quaternion (x, y, z, w)."""
    t = float(np.trace(R))

    if t > 0.0:
        s = math.sqrt(t + 1.0) * 2.0
        w = 0.25 * s
        x = (R[2, 1] - R[1, 2]) / s
        y = (R[0, 2] - R[2, 0]) / s
        z = (R[1, 0] - R[0, 1]) / s
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2.0
        w = (R[2, 1] - R[1, 2]) / s
        x = 0.25 * s
        y = (R[0, 1] + R[1, 0]) / s
        z = (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2.0
        w = (R[0, 2] - R[2, 0]) / s
        x = (R[0, 1] + R[1, 0]) / s
        y = 0.25 * s
        z = (R[1, 2] + R[2, 1]) / s
    else:
        s = math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2.0
        w = (R[1, 0] - R[0, 1]) / s
        x = (R[0, 2] + R[2, 0]) / s
        y = (R[1, 2] + R[2, 1]) / s
        z = 0.25 * s

    return x, y, z, w


def camera_rotation(yaw_deg, tilt_deg):
    """Rotation of the optical frame expressed in the body FRD frame.

    Uses the same convention as target_localizer:
    base camera frame = body axes (image-up = forward, image-right = right),
    then rotated by yaw (about Z) and tilt (about Y).
    """
    # Optical (x right, y down, z forward) -> base body axes.
    #   body X (forward) = -optical Y
    #   body Y (right)   =  optical X
    #   body Z (down)    =  optical Z
    optical_to_base = np.array([
        [0.0, -1.0, 0.0],
        [1.0,  0.0, 0.0],
        [0.0,  0.0, 1.0]
    ])

    yaw = math.radians(yaw_deg)
    tilt = math.radians(tilt_deg)

    Rz = np.array([
        [math.cos(yaw), -math.sin(yaw), 0.0],
        [math.sin(yaw),  math.cos(yaw), 0.0],
        [0.0, 0.0, 1.0]
    ])
    Ry = np.array([
        [math.cos(tilt), 0.0, math.sin(tilt)],
        [0.0, 1.0, 0.0],
        [-math.sin(tilt), 0.0, math.cos(tilt)]
    ])

    return Ry @ Rz @ optical_to_base


class CameraTFBroadcaster(Node):

    def __init__(self):
        super().__init__('camera_tf_broadcaster')

        self.broadcaster = StaticTransformBroadcaster(self)

        # Camera optical centre relative to the PX4 body origin, FRD
        # (x forward, y right, z down). The simulation config has no
        # entry, so it keeps the original 0.10 m above the body origin.
        offset = getattr(
            CONFIG, 'CAMERA_TRANSLATION_BODY_M', [0.0, 0.0, -0.10]
        )
        yaw_deg = float(getattr(CONFIG, 'CAMERA_YAW_DEG', 0.0))
        tilt_deg = float(getattr(CONFIG, 'CAMERA_TILT_DEG', 0.0))

        transform = TransformStamped()
        transform.header.stamp = self.get_clock().now().to_msg()
        transform.header.frame_id = 'body_frd'
        transform.child_frame_id = 'camera_optical_frame'

        transform.transform.translation.x = float(offset[0])
        transform.transform.translation.y = float(offset[1])
        transform.transform.translation.z = float(offset[2])

        qx, qy, qz, qw = matrix_to_quaternion(
            camera_rotation(yaw_deg, tilt_deg)
        )
        transform.transform.rotation.x = qx
        transform.transform.rotation.y = qy
        transform.transform.rotation.z = qz
        transform.transform.rotation.w = qw

        self.broadcaster.sendTransform(transform)

        self.get_logger().info(
            f'Published body_frd -> camera_optical_frame '
            f'({getattr(CONFIG, "ENVIRONMENT", "?")}): '
            f'offset=({offset[0]:.3f}, {offset[1]:.3f}, {offset[2]:.3f}) m, '
            f'yaw={yaw_deg:.1f} deg, tilt={tilt_deg:.1f} deg'
        )


def main(args=None):

    rclpy.init(args=args)

    node = CameraTFBroadcaster()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()