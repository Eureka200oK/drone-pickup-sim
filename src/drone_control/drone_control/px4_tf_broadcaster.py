
import rclpy

from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from geometry_msgs.msg import TransformStamped
from px4_msgs.msg import VehicleLocalPosition, VehicleAttitude
from tf2_ros import TransformBroadcaster


class PX4TFBroadcaster(Node):

    def __init__(self):
        super().__init__('px4_tf_broadcaster')

        self.tf_broadcaster = TransformBroadcaster(self)

        self.position = None
        self.attitude = None

        self.create_subscription(
            VehicleLocalPosition,
            '/fmu/out/vehicle_local_position_v1',
            self.position_callback,
            qos_profile_sensor_data
        )

        self.create_subscription(
            VehicleAttitude,
            '/fmu/out/vehicle_attitude',
            self.attitude_callback,
            qos_profile_sensor_data
        )

        self.get_logger().info(
            'PX4 TF broadcaster started'
        )

    def position_callback(self, msg):
        if not msg.xy_valid or not msg.z_valid:
            return

        self.position = msg
        self.publish_transform()

    def attitude_callback(self, msg):
        self.attitude = msg
        self.publish_transform()

    def publish_transform(self):

        if self.position is None or self.attitude is None:
            return

        transform = TransformStamped()

        transform.header.stamp = self.get_clock().now().to_msg()
        transform.header.frame_id = 'local_ned'
        transform.child_frame_id = 'body_frd'

        # PX4 position in NED coordinates
        transform.transform.translation.x = float(self.position.x)
        transform.transform.translation.y = float(self.position.y)
        transform.transform.translation.z = float(self.position.z)

        # PX4 quaternion order: [w, x, y, z]
        # ROS quaternion order: x, y, z, w
        q = self.attitude.q

        transform.transform.rotation.x = float(q[1])
        transform.transform.rotation.y = float(q[2])
        transform.transform.rotation.z = float(q[3])
        transform.transform.rotation.w = float(q[0])

        self.tf_broadcaster.sendTransform(transform)


def main(args=None):
    rclpy.init(args=args)

    node = PX4TFBroadcaster()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
