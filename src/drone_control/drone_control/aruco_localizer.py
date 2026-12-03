
import cv2
import numpy as np
import rclpy

from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from drone_control.config_loader import CONFIG

from sensor_msgs.msg import CameraInfo
from std_msgs.msg import Float32MultiArray
from geometry_msgs.msg import PoseStamped


class ArucoLocalizer(Node):

    def __init__(self):
        super().__init__('aruco_localizer')

        # Import hardware-dependent configuration

        self.marker_size = float(CONFIG.MARKER_SIZE_M)

        self.marker_ids = [
            int(CONFIG.START_MARKER_ID),
            int(CONFIG.DESTINATION_MARKER_ID)
        ]

        
        # Live CameraInfo will replace these values when received.
        self.camera_matrix = np.array([
            [CONFIG.FX, 0.0, CONFIG.CX],
            [0.0, CONFIG.FY, CONFIG.CY],
            [0.0, 0.0, 1.0]
        ], dtype=np.float64)

        self.dist_coeffs = np.array(
            CONFIG.DISTORTION, dtype=np.float64
        ).reshape(-1, 1)

        self.camera_info_received = False

        # Publishers: one pose topic per marker
        self.pose_publishers = {}

        for marker_id in self.marker_ids:
            self.pose_publishers[marker_id] = (
                self.create_publisher(
                    PoseStamped,
                    f'/aruco/marker_{marker_id}/pose',
                    10
                )
            )

        # Camera calibration subscription
        self.create_subscription(
            CameraInfo,
            CONFIG.CAMERA_INFO_TOPIC,
            self.camera_info_callback,
            qos_profile_sensor_data
        )

        # Four-corner detections from aruco_detector
        self.create_subscription(
            Float32MultiArray,
            '/aruco/corners',
            self.corners_callback,
            10
        )

        # Required object-point order for SOLVEPNP_IPPE_SQUARE:
        # top-left, top-right, bottom-right, bottom-left
        half = self.marker_size / 2.0

        self.object_points = np.array([
            [-half,  half, 0.0],
            [ half,  half, 0.0],
            [ half, -half, 0.0],
            [-half, -half, 0.0]
        ], dtype=np.float64)

        self.get_logger().info(
            'ArUco localizer started. Waiting for camera calibration '
            'and marker corners.'
        )

    def camera_info_callback(self, msg):

        self.camera_matrix = np.array(
            msg.k, dtype=np.float64
        ).reshape(3, 3)

        self.dist_coeffs = np.array(
            msg.d, dtype=np.float64
        ).reshape(-1, 1)

        self.camera_info_received = True

    @staticmethod
    def rotation_to_quaternion(rotation_matrix):

        # Convert a 3x3 rotation matrix to quaternion (x, y, z, w)
        trace = np.trace(rotation_matrix)

        if trace > 0.0:
            s = np.sqrt(trace + 1.0) * 2.0
            qw = 0.25 * s
            qx = (rotation_matrix[2, 1] -
                  rotation_matrix[1, 2]) / s
            qy = (rotation_matrix[0, 2] -
                  rotation_matrix[2, 0]) / s
            qz = (rotation_matrix[1, 0] -
                  rotation_matrix[0, 1]) / s

        else:
            i = np.argmax(np.diag(rotation_matrix))

            if i == 0:
                s = np.sqrt(
                    1.0 + rotation_matrix[0, 0]
                    - rotation_matrix[1, 1]
                    - rotation_matrix[2, 2]
                ) * 2.0

                qw = (rotation_matrix[2, 1] -
                      rotation_matrix[1, 2]) / s
                qx = 0.25 * s
                qy = (rotation_matrix[0, 1] +
                      rotation_matrix[1, 0]) / s
                qz = (rotation_matrix[0, 2] +
                      rotation_matrix[2, 0]) / s

            elif i == 1:
                s = np.sqrt(
                    1.0 + rotation_matrix[1, 1]
                    - rotation_matrix[0, 0]
                    - rotation_matrix[2, 2]
                ) * 2.0

                qw = (rotation_matrix[0, 2] -
                      rotation_matrix[2, 0]) / s
                qx = (rotation_matrix[0, 1] +
                      rotation_matrix[1, 0]) / s
                qy = 0.25 * s
                qz = (rotation_matrix[1, 2] +
                      rotation_matrix[2, 1]) / s

            else:
                s = np.sqrt(
                    1.0 + rotation_matrix[2, 2]
                    - rotation_matrix[0, 0]
                    - rotation_matrix[1, 1]
                ) * 2.0

                qw = (rotation_matrix[1, 0] -
                      rotation_matrix[0, 1]) / s
                qx = (rotation_matrix[0, 2] +
                      rotation_matrix[2, 0]) / s
                qy = (rotation_matrix[1, 2] +
                      rotation_matrix[2, 1]) / s
                qz = 0.25 * s

        return qx, qy, qz, qw

    def corners_callback(self, msg):

        if not self.camera_info_received:
            return

        # Each marker record contains 9 values:
        # ID, x1, y1, x2, y2, x3, y3, x4, y4
        if len(msg.data) % 9 != 0:
            self.get_logger().error(
                'Invalid /aruco/corners message length.'
            )
            return

        for start in range(0, len(msg.data), 9):

            marker_id = int(msg.data[start])

            if marker_id not in self.marker_ids:
                continue

            image_points = np.array(
                msg.data[start + 1:start + 9],
                dtype=np.float64
            ).reshape(4, 2)

            success, rvec, tvec = cv2.solvePnP(
            self.object_points,
            image_points,
            self.camera_matrix,
            self.dist_coeffs,
            flags=cv2.SOLVEPNP_IPPE_SQUARE
            )

            if not success:
                continue

            # Reject markers behind or too close to the camera
            if tvec[2, 0] <= 0.0:
                continue

            # Calculate reprojection error
            projected_points, _ = cv2.projectPoints(
                self.object_points,
                rvec,
                tvec,
                self.camera_matrix,
                self.dist_coeffs
            )

            projected_points = projected_points.reshape(4, 2)

            reprojection_error = np.mean(
                np.linalg.norm(projected_points - image_points, axis=1)
            )

            # Reject poor PnP estimates
            if reprojection_error > 2.0:
                self.get_logger().warning(
                    f'Marker {marker_id} rejected: '
                    f'reprojection error={reprojection_error:.2f}px'
                )
                continue

            # Convert rotation vector to rotation matrix
            rotation_matrix, _ = cv2.Rodrigues(rvec)

            qx, qy, qz, qw = (
                self.rotation_to_quaternion(rotation_matrix)
            )

            pose_msg = PoseStamped()
            pose_msg.header.stamp = self.get_clock().now().to_msg()
            pose_msg.header.frame_id = 'camera_optical_frame'

            pose_msg.pose.position.x = float(tvec[0, 0])
            pose_msg.pose.position.y = float(tvec[1, 0])
            pose_msg.pose.position.z = float(tvec[2, 0])

            pose_msg.pose.orientation.x = float(qx)
            pose_msg.pose.orientation.y = float(qy)
            pose_msg.pose.orientation.z = float(qz)
            pose_msg.pose.orientation.w = float(qw)

            self.pose_publishers[marker_id].publish(pose_msg)

            self.get_logger().info(
                f'Marker {marker_id}: '
                f'x={tvec[0, 0]:.3f} m, '
                f'y={tvec[1, 0]:.3f} m, '
                f'z={tvec[2, 0]:.3f} m'
            )


def main(args=None):

    rclpy.init(args=args)

    node = ArucoLocalizer()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
