import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from geometry_msgs.msg import PointStamped, PoseStamped
from px4_msgs.msg import VehicleLocalPosition


class ApproachNode(Node):
    def __init__(self):
        super().__init__('approach_node')
        self.declare_parameter('hover_height_m', 3.0)
        self.declare_parameter('min_height_m', 1.0)
        self.declare_parameter('descend', False)
        self.declare_parameter('descend_step_m', 0.25)
        self.declare_parameter('align_tol_m', 0.15)
        self.declare_parameter('align_time_s', 1.0)
        self.declare_parameter('max_jump_m', 0.75)
        self.declare_parameter('lost_timeout_s', 1.0)
        self.declare_parameter('min_hits', 3)

        qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         history=HistoryPolicy.KEEP_LAST, depth=1)
        self.create_subscription(PointStamped, '/target/position_ned', self.on_target, 10)
        self.create_subscription(VehicleLocalPosition, '/fmu/out/vehicle_local_position_v1',
                                 self.on_pos, qos)
        self.pub = self.create_publisher(PoseStamped, '/mission/goal', 10)

        self.est = None                     # filtered target (N, E)
        self.est_t = None
        self.hits = 0
        self.height = self.get_parameter('hover_height_m').value
        self.aligned_since = None
        self.pos = None
        self.create_timer(0.1, self.tick)

    def on_pos(self, msg):
        if msg.xy_valid and msg.z_valid:
            self.pos = np.array([msg.x, msg.y, msg.z])

    def on_target(self, msg):
        m = np.array([msg.point.x, msg.point.y])
        if self.est is not None and np.linalg.norm(m - self.est) > self.get_parameter('max_jump_m').value:
            self.hits = 0                   # outlier: ignore it
            return
        self.hits += 1
        self.est = m if self.est is None else 0.7 * self.est + 0.3 * m
        self.est_t = self.get_clock().now()

    def tick(self):
        now = self.get_clock().now()
        if self.est is not None:
            age = (now - self.est_t).nanoseconds * 1e-9
            if age > self.get_parameter('lost_timeout_s').value:
                self.est = None
                self.hits = 0
                self.aligned_since = None
                self.get_logger().warn('Target lost: holding the last goal')
                return
        if self.est is None or self.hits < self.get_parameter('min_hits').value or self.pos is None:
            return

        err = float(np.linalg.norm(self.pos[:2] - self.est))

        if self.get_parameter('descend').value:
            if err < self.get_parameter('align_tol_m').value:
                if self.aligned_since is None:
                    self.aligned_since = now
                elif ((now - self.aligned_since).nanoseconds * 1e-9 >= self.get_parameter('align_time_s').value
                      and self.height > self.get_parameter('min_height_m').value):
                    self.height = max(self.get_parameter('min_height_m').value,
                                      self.height - self.get_parameter('descend_step_m').value)
                    self.aligned_since = None
            else:
                self.aligned_since = None

        goal = PoseStamped()
        goal.header.stamp = now.to_msg()
        goal.header.frame_id = 'ned'
        goal.pose.position.x = float(self.est[0])
        goal.pose.position.y = float(self.est[1])
        goal.pose.position.z = -float(self.height)
        self.pub.publish(goal)

        self.get_logger().info(
            f'target N={self.est[0]:.2f} E={self.est[1]:.2f} | horizontal error={err:.2f} m | height={self.height:.2f}',
            throttle_duration_sec=1.0)


def main():
    rclpy.init()
    rclpy.spin(ApproachNode())