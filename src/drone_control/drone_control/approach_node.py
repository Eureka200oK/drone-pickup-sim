import numpy as np
import rclpy

from rclpy.node import Node
from rclpy.qos import (
    QoSProfile, ReliabilityPolicy,
    DurabilityPolicy, HistoryPolicy
)

from geometry_msgs.msg import PointStamped, PoseStamped
from px4_msgs.msg import VehicleLocalPosition
from std_msgs.msg import Bool, String


class ApproachNode(Node):
    """Co-pilot for the colour-based pickup.

    Inputs : /target/position_ned (colour target from target_localizer)
             /approach/enable     (from mission_manager)
    Outputs: /approach/goal       (absolute NED goal, never sent to PX4
                                   directly; mission_manager forwards it)
             /approach/status     SEARCHING | ALIGNING | DESCENDING | READY

    Behaviour: filter the target, fly above it, hold alignment, descend one
    step at a time (re-aligning after every step), and report READY once
    the pickup height is reached and aligned. READY is latched until the
    node is disabled.
    """

    def __init__(self):
        super().__init__('approach_node')

        self.declare_parameter('hover_height_m', 3.0)
        self.declare_parameter('min_height_m', 1.0)      # pickup height
        self.declare_parameter('descend', True)
        self.declare_parameter('descend_step_m', 0.25)
        self.declare_parameter('align_tol_m', 0.15)
        self.declare_parameter('align_time_s', 1.0)
        self.declare_parameter('max_jump_m', 0.75)
        self.declare_parameter('lost_timeout_s', 1.0)
        self.declare_parameter('min_hits', 3)
        self.declare_parameter('filter_alpha', 0.3)

        p = self.get_parameter
        self.hover_height = float(p('hover_height_m').value)
        self.min_height = float(p('min_height_m').value)
        self.descend = bool(p('descend').value)
        self.step = float(p('descend_step_m').value)
        self.align_tol = float(p('align_tol_m').value)
        self.align_time = float(p('align_time_s').value)
        self.max_jump = float(p('max_jump_m').value)
        self.lost_timeout = float(p('lost_timeout_s').value)
        self.min_hits = int(p('min_hits').value)
        self.alpha = float(p('filter_alpha').value)

        if not 0.0 < self.alpha <= 1.0:
            raise ValueError('filter_alpha must be in (0, 1]')

        px4_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )

        self.create_subscription(
            PointStamped, '/target/position_ned', self.on_target, 10
        )
        self.create_subscription(
            VehicleLocalPosition,
            '/fmu/out/vehicle_local_position_v1',
            self.on_position, px4_qos
        )
        self.create_subscription(
            Bool, '/approach/enable', self.on_enable, 10
        )

        self.goal_pub = self.create_publisher(
            PoseStamped, '/approach/goal', 10
        )
        self.status_pub = self.create_publisher(
            String, '/approach/status', 10
        )

        self.position = None
        self.enabled = False
        self.reset()

        self.create_timer(0.1, self.tick)
        self.get_logger().info(
            'Approach node started (colour target). Waiting for enable.'
        )

    # ------------------------------------------------------------ helpers
    def reset(self):
        self.filtered = None
        self.last_target_time = None
        self.hits = 0
        self.rejects = 0
        self.z_cmd = -self.hover_height
        self.align_start = None
        self.ready = False
        self.goal = None
        self.status = 'SEARCHING'

    def elapsed(self, t):
        return (self.get_clock().now() - t).nanoseconds / 1e9

    # ---------------------------------------------------------- callbacks
    def on_position(self, msg):
        if msg.xy_valid and msg.z_valid:
            p = np.array([msg.x, msg.y, msg.z], dtype=float)
            if np.all(np.isfinite(p)):
                self.position = p

    def on_enable(self, msg):
        if msg.data and not self.enabled:
            self.reset()
            self.get_logger().info('Approach enabled.')
        elif not msg.data and self.enabled:
            self.reset()
            self.get_logger().info('Approach disabled.')
        self.enabled = bool(msg.data)

    def on_target(self, msg):
        if not self.enabled or self.ready:
            return

        m = np.array([msg.point.x, msg.point.y, msg.point.z], dtype=float)
        if not np.all(np.isfinite(m)):
            return

        # Reject sudden jumps; give up on the old estimate if it persists.
        if self.filtered is not None:
            jump = np.linalg.norm(m[:2] - self.filtered[:2])
            if jump > self.max_jump:
                self.rejects += 1
                self.get_logger().warning(
                    f'Target jump rejected: {jump:.2f} m',
                    throttle_duration_sec=1.0
                )
                if self.rejects < 10:
                    return
                self.filtered = None
                self.hits = 0

        self.rejects = 0

        if self.filtered is None:
            self.filtered = m
        else:
            self.filtered = self.alpha * m + (1.0 - self.alpha) * self.filtered

        self.last_target_time = self.get_clock().now()
        self.hits += 1

    # -------------------------------------------------------------- logic
    def tick(self):
        if not self.enabled or self.position is None:
            self.status = 'SEARCHING'
            self.publish()
            return

        if self.ready:
            self.status = 'READY'
            self.publish()
            return

        # Target lost: hold the last goal and wait for it to come back.
        if (self.filtered is not None
                and self.elapsed(self.last_target_time) > self.lost_timeout):
            self.get_logger().warning(
                'Target lost. Holding position.',
                throttle_duration_sec=2.0
            )
            self.filtered = None
            self.hits = 0
            self.align_start = None

        if self.filtered is None or self.hits < self.min_hits:
            self.status = 'SEARCHING'
            self.publish()
            return

        target = self.filtered
        err_xy = float(np.linalg.norm(self.position[:2] - target[:2]))
        err_z = abs(float(self.position[2]) - self.z_cmd)
        z_ok = err_z <= self.align_tol

        if err_xy <= self.align_tol and z_ok:
            if self.align_start is None:
                self.align_start = self.get_clock().now()

            if self.elapsed(self.align_start) >= self.align_time:
                height = -self.z_cmd
                if self.descend and height - self.min_height > 1e-3:
                    new_h = max(self.min_height, height - self.step)
                    self.z_cmd = -new_h
                    self.align_start = None
                    self.status = 'DESCENDING'
                    self.get_logger().info(
                        f'Aligned. Descending to {new_h:.2f} m.'
                    )
                else:
                    self.ready = True
                    self.status = 'READY'
                    self.get_logger().info(
                        f'READY for pickup at {height:.2f} m '
                        f'(horizontal error {err_xy:.2f} m).'
                    )
            else:
                self.status = 'ALIGNING'
        else:
            self.align_start = None
            self.status = (
                'DESCENDING' if (err_xy <= self.align_tol and not z_ok)
                else 'ALIGNING'
            )

        self.goal = np.array([target[0], target[1], self.z_cmd])
        self.publish()

    def publish(self):
        self.status_pub.publish(String(data=self.status))

        if self.enabled and self.goal is not None:
            msg = PoseStamped()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = 'local_ned'
            msg.pose.position.x = float(self.goal[0])
            msg.pose.position.y = float(self.goal[1])
            msg.pose.position.z = float(self.goal[2])
            msg.pose.orientation.w = 1.0
            self.goal_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = ApproachNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()