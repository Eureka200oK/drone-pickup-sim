
import math

import rclpy
from rclpy.node import Node
from rclpy.duration import Duration

from geometry_msgs.msg import PoseStamped, PointStamped
from tf2_ros import Buffer, TransformListener, TransformException
from tf2_geometry_msgs import do_transform_pose


class CoordinateTransformer(Node):

    def __init__(self):
        super().__init__('coordinate_transformer')

        # Parameters
        self.declare_parameter('target_frame', 'local_ned')
        self.declare_parameter('alpha', 0.2)
        self.declare_parameter('filter_reset_time', 1.0)

        self.target_frame = self.get_parameter(
            'target_frame'
        ).value

        self.alpha = float(self.get_parameter('alpha').value)
        self.filter_reset_time = float(
            self.get_parameter('filter_reset_time').value
        )

        if not 0.0 < self.alpha <= 1.0:
            raise ValueError('alpha must be in the range (0, 1]')

        # TF2
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(
            self.tf_buffer, self
        )

        # Independent filter states for both markers
        self.filtered_positions = {
            0: None,
            1: None
        }

        self.last_seen = {
            0: None,
            1: None
        }

        # Marker subscriptions
        self.create_subscription(
            PoseStamped,
            '/aruco/marker_0/pose',
            lambda msg: self.transform_marker(msg, 0),
            10
        )

        self.create_subscription(
            PoseStamped,
            '/aruco/marker_1/pose',
            lambda msg: self.transform_marker(msg, 1),
            10
        )

        # Raw position publishers (existing topics preserved)
        self.raw_publishers = {
            0: self.create_publisher(
                PointStamped,
                '/aruco/marker_0/position_ned',
                10
            ),
            1: self.create_publisher(
                PointStamped,
                '/aruco/marker_1/position_ned',
                10
            )
        }

        # Filtered position publishers (new topics)
        self.filtered_publishers = {
            0: self.create_publisher(
                PointStamped,
                '/aruco/marker_0/position_ned_filtered',
                10
            ),
            1: self.create_publisher(
                PointStamped,
                '/aruco/marker_1/position_ned_filtered',
                10
            )
        }

        self.get_logger().info(
            f'Coordinate transformer started. '
            f'Frame={self.target_frame}, alpha={self.alpha}'
        )

    def transform_marker(self, msg, marker_id):

        source_frame = msg.header.frame_id

        if not source_frame:
            self.get_logger().warning(
                'Received marker pose without frame_id'
            )
            return

        try:
            transform = self.tf_buffer.lookup_transform(
                self.target_frame,
                source_frame,
                rclpy.time.Time(),
                timeout=Duration(seconds=0.2)
            )

            transformed_pose = do_transform_pose(
                msg.pose, transform
            )

            # Build raw NED position
            raw = PointStamped()
            raw.header.stamp = msg.header.stamp
            raw.header.frame_id = self.target_frame
            raw.point = transformed_pose.position

            x = raw.point.x
            y = raw.point.y
            z = raw.point.z

            # Reject invalid measurements
            if not all(math.isfinite(v) for v in (x, y, z)):
                self.get_logger().warning(
                    f'Invalid position for marker {marker_id}'
                )
                return

            # Publish unfiltered position
            self.raw_publishers[marker_id].publish(raw)

            now = self.get_clock().now()
            previous_time = self.last_seen[marker_id]

            # Reset filter if marker was missing for too long
            if previous_time is not None:
                gap = (now - previous_time).nanoseconds / 1e9

                if gap > self.filter_reset_time:
                    self.filtered_positions[marker_id] = None

            self.last_seen[marker_id] = now

            previous = self.filtered_positions[marker_id]

            # Initialize filter with first measurement
            if previous is None:
                filtered = [x, y, z]

            else:
                # Exponential Moving Average
                a = self.alpha

                filtered = [
                    a * x + (1.0 - a) * previous[0],
                    a * y + (1.0 - a) * previous[1],
                    a * z + (1.0 - a) * previous[2]
                ]

            self.filtered_positions[marker_id] = filtered

            # Publish filtered position
            output = PointStamped()
            output.header.stamp = msg.header.stamp
            output.header.frame_id = self.target_frame

            output.point.x = filtered[0]
            output.point.y = filtered[1]
            output.point.z = filtered[2]

            self.filtered_publishers[marker_id].publish(output)

            self.get_logger().info(
                f'Marker {marker_id}: '
                f'raw=({x:.3f}, {y:.3f}, {z:.3f}) '
                f'filtered=({filtered[0]:.3f}, '
                f'{filtered[1]:.3f}, {filtered[2]:.3f})',
                throttle_duration_sec=1.0
            )

        except TransformException as ex:
            self.get_logger().warning(
                f'Cannot transform marker {marker_id}: {ex}',
                throttle_duration_sec=2.0
            )


def main(args=None):

    rclpy.init(args=args)

    node = CoordinateTransformer()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
