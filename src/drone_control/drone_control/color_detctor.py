import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from cv_bridge import CvBridge
from sensor_msgs.msg import Image
from vision_msgs.msg import Detection2D, Detection2DArray

# OpenCV HSV: H is 0-179, S and V are 0-255. Each colour is a list of (low, high) ranges.
COLORS = {
    'red':    [((0, 120, 70), (10, 255, 255)), ((170, 120, 70), (179, 255, 255))],
    'green':  [((40, 100, 50), (85, 255, 255))],
    'blue':   [((100, 120, 50), (130, 255, 255))],
    'yellow': [((20, 100, 100), (35, 255, 255))],
}


class ColorDetector(Node):
    def __init__(self):
        super().__init__('color_detector')
        self.declare_parameter('target_color', 'red')
        self.declare_parameter('min_area_px', 30)
        self.bridge = CvBridge()
        self.kernel = np.ones((3, 3), np.uint8)
        self.create_subscription(Image, '/camera/image_raw', self.on_image,
                                 qos_profile_sensor_data)
        self.det_pub = self.create_publisher(Detection2DArray, '/vision/detections', 10)
        self.dbg_pub = self.create_publisher(Image, '/vision/debug_image', 10)

    def on_image(self, msg):
        color = self.get_parameter('target_color').value
        min_area = self.get_parameter('min_area_px').value

        bgr = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)

        mask = np.zeros(hsv.shape[:2], np.uint8)
        for lo, hi in COLORS[color]:
            mask |= cv2.inRange(hsv, np.array(lo), np.array(hi))
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, self.kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, self.kernel)

        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        out = Detection2DArray()
        out.header = msg.header
        if contours:
            c = max(contours, key=cv2.contourArea)
            if cv2.contourArea(c) >= min_area:
                x, y, w, h = cv2.boundingRect(c)
                d = Detection2D()
                d.header = msg.header
                d.bbox.center.position.x = x + w / 2.0
                d.bbox.center.position.y = y + h / 2.0
                d.bbox.size_x = float(w)
                d.bbox.size_y = float(h)
                out.detections.append(d)
                cv2.rectangle(bgr, (x, y), (x + w, y + h), (255, 0, 255), 2)

        self.det_pub.publish(out)
        self.dbg_pub.publish(self.bridge.cv2_to_imgmsg(bgr, 'bgr8'))


def main():
    rclpy.init()
    rclpy.spin(ColorDetector())