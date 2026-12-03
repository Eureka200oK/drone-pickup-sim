
import cv2
import numpy as np
import rclpy

from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Float32MultiArray
from drone_control.config_loader import CONFIG

from cv_bridge import CvBridge
from sensor_msgs.msg import Image
from vision_msgs.msg import (
    Detection2D,
    Detection2DArray,
    ObjectHypothesisWithPose
)


class ArucoDetector(Node):

    def __init__(self):
        super().__init__('aruco_detector')

        # Parameters
        self.declare_parameter(
            'dictionary', CONFIG.ARUCO_DICTIONARY
        )
        self.declare_parameter(
            'allowed_marker_ids',
            [CONFIG.START_MARKER_ID, CONFIG.DESTINATION_MARKER_ID]
        )

        dictionary_name = self.get_parameter('dictionary').value

        self.allowed_ids = set(
            self.get_parameter('allowed_marker_ids').value
        )
        # Check OpenCV ArUco availability
        if not hasattr(cv2, 'aruco'):
            raise RuntimeError(
                'OpenCV ArUco module not found. '
                'Install opencv-contrib-python.'
            )

        # Select ArUco dictionary
        dictionary_id = getattr(
            cv2.aruco, dictionary_name, None
        )

        if dictionary_id is None:
            raise ValueError(
                f'Unknown ArUco dictionary: {dictionary_name}'
            )

        self.dictionary = cv2.aruco.getPredefinedDictionary(
            dictionary_id
        )

        if hasattr(cv2.aruco, 'DetectorParameters'):
            self.parameters = cv2.aruco.DetectorParameters()
        else:
            self.parameters = cv2.aruco.DetectorParameters_create()

        # Support both newer and older OpenCV APIs
        if hasattr(cv2.aruco, 'ArucoDetector'):
            self.detector = cv2.aruco.ArucoDetector(
                self.dictionary,
                self.parameters
            )
        else:
            self.detector = None

        self.bridge = CvBridge()

        # Camera subscription
        self.create_subscription(
            Image,
            CONFIG.CAMERA_IMAGE_TOPIC,
            self.image_callback,
            qos_profile_sensor_data
        )

        # Marker detection publisher
        self.det_pub = self.create_publisher(
            Detection2DArray,
            '/aruco/detections',
            10
        )

        self.corners_pub = self.create_publisher(
            Float32MultiArray,
            '/aruco/corners',
            10
        )

        # Debug image publisher
        self.debug_pub = self.create_publisher(
            Image,
            '/aruco/debug_image',
            10
        )

        self.get_logger().info(
            'ArUco detector started. Looking for IDs: '
            f'{sorted(self.allowed_ids)}'
        )

    def detect_markers(self, gray):

        if self.detector is not None:
            corners, ids, rejected = (
                self.detector.detectMarkers(gray)
            )
        else:
            corners, ids, rejected = (
                cv2.aruco.detectMarkers(
                    gray,
                    self.dictionary,
                    parameters=self.parameters
                )
            )

        return corners, ids

    def image_callback(self, msg):

        # Convert ROS image to OpenCV image
        image = self.bridge.imgmsg_to_cv2(
            msg,
            desired_encoding='bgr8'
        )

        gray = cv2.cvtColor(
            image,
            cv2.COLOR_BGR2GRAY
        )

        corners, ids = self.detect_markers(gray)

        output = Detection2DArray()
        output.header = msg.header

        corners_output = Float32MultiArray()

        detected_ids = []

        if ids is not None:

            for i, marker_id in enumerate(ids.flatten()):

                marker_id = int(marker_id)

                # Ignore markers other than IDs 0 and 1
                if marker_id not in self.allowed_ids:
                    continue

                detected_ids.append(marker_id)

                marker_corners = corners[i][0]

                # Publish: marker ID followed by its four (x, y) corners.
                # Each marker occupies 9 values.
                corners_output.data.extend([
                    float(marker_id),
                    *marker_corners.astype(float).flatten().tolist()
                ])

                # Bounding box
                x_min = float(np.min(marker_corners[:, 0]))
                x_max = float(np.max(marker_corners[:, 0]))

                y_min = float(np.min(marker_corners[:, 1]))
                y_max = float(np.max(marker_corners[:, 1]))

                detection = Detection2D()
                detection.header = msg.header

                detection.bbox.center.position.x = (
                    x_min + x_max
                ) / 2.0

                detection.bbox.center.position.y = (
                    y_min + y_max
                ) / 2.0

                detection.bbox.size_x = x_max - x_min
                detection.bbox.size_y = y_max - y_min

                # Store marker ID in the detection result
                hypothesis = ObjectHypothesisWithPose()
                hypothesis.hypothesis.class_id = str(marker_id)
                hypothesis.hypothesis.score = 1.0

                detection.results.append(hypothesis)
                output.detections.append(detection)

                # Draw marker boundary and ID
                cv2.polylines(
                    image,
                    [marker_corners.astype(np.int32)],
                    True,
                    (0, 255, 0),
                    3
                )

                center = np.mean(
                    marker_corners,
                    axis=0
                ).astype(int)

                cv2.putText(
                    image,
                    f'Marker ID: {marker_id}',
                    (center[0], center[1] - 10),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.7,
                    (0, 0, 255),
                    2
                )

        self.det_pub.publish(output)
        self.corners_pub.publish(corners_output)

        debug_msg = self.bridge.cv2_to_imgmsg(
            image,
            encoding='bgr8'
        )

        debug_msg.header = msg.header
        self.debug_pub.publish(debug_msg)

        if detected_ids:
            self.get_logger().info(
                f'Detected marker IDs: {sorted(detected_ids)}'
            )


def main(args=None):

    rclpy.init(args=args)

    node = ArucoDetector()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
