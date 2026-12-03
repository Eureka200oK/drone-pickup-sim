
import math

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TransformStamped
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster


class CameraTFBroadcaster(Node):

    def __init__(self):
        super().__init__('camera_tf_broadcaster')

        self.broadcaster = StaticTransformBroadcaster(self)

        transform = TransformStamped()

        transform.header.stamp = self.get_clock().now().to_msg()
        transform.header.frame_id = 'body_frd'
        transform.child_frame_id = 'camera_optical_frame'

        # Camera optical origin relative to PX4 body origin.
        # PX4 body origin corresponds approximately to Gazebo model origin.
        # Camera is 0.10 m above that origin.
        transform.transform.translation.x = 0.0
        transform.transform.translation.y = 0.0
        transform.transform.translation.z = -0.10

        # Rotation:
        # Optical X (right)  -> Body Y (right)
        # Optical Y (down)   -> Body -X (backward)
        # Optical Z (forward)-> Body Z (down)
        #
        # Rotation matrix:
        # [ 0  -1   0 ]
        # [ 1   0   0 ]
        # [ 0   0   1 ]

        transform.transform.rotation.x = 0.0
        transform.transform.rotation.y = 0.0
        transform.transform.rotation.z = math.sqrt(0.5)
        transform.transform.rotation.w = math.sqrt(0.5)

        self.broadcaster.sendTransform(transform)

        self.get_logger().info(
            'Published corrected body_frd -> camera_optical_frame'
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
