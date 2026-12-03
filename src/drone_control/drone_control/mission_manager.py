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


class MarkerEstimate:
    """Average of the most recent consistent marker samples (NED)."""

    def __init__(self, min_hits, max_jump, reset_after=15):
        self.min_hits = min_hits
        self.max_jump = max_jump
        self.reset_after = reset_after
        self.clear()

    def clear(self):
        self.samples = []
        self.rejects = 0
        self.position = None

    def add(self, m):
        """Add a sample. Returns True the first time the estimate locks."""
        if self.samples:
            mean = np.mean(self.samples, axis=0)
            if np.linalg.norm(m[:2] - mean[:2]) > self.max_jump:
                self.rejects += 1
                # Probably locked onto a bad estimate: start over.
                if self.rejects >= self.reset_after:
                    self.clear()
                return False

        self.rejects = 0
        self.samples.append(m)
        if len(self.samples) > self.min_hits:
            self.samples.pop(0)

        if len(self.samples) >= self.min_hits:
            first = self.position is None
            self.position = np.mean(self.samples, axis=0)
            return first
        return False


class MissionManager(Node):
    """Pilot-in-command: owns the mission sequence.

    TAKEOFF -> SEARCH -> APPROACH -> PICKUP -> CLIMB -> GO_DROP
    -> DESCEND_DROP -> RELEASE -> CLIMB -> RETURN_HOME -> HOME_REFINE
    -> LAND

    HOME_REFINE hovers over home and re-centres on ArUco marker 0 before
    landing. If marker 0 is not seen (or looks implausible) the remembered
    PX4 home is used instead.

    - Colour detection / approach / descent is delegated to approach_node
      (enabled via /approach/enable, reports via /approach/status).
    - ArUco marker 1 gives the drop location, marker 0 the landing spot.
    - Only this node publishes /mission/goal (offboard_commander is the
      only node that talks to PX4 setpoints).
    - Magnet is a plain on/off level on /magnet/enable.
    - If IR feedback is enabled and the object is not detected on the
      magnet, the pickup is retried (climb, reset approach, search again)
      up to `max_pickup_attempts` times before aborting.
    - While carrying the object, losing the IR "attached" signal for
      `attach_lost_s` aborts the mission (magnet off, return home, land).
    """

    def __init__(self):
        super().__init__('mission_manager')

        self.declare_parameter('hover_height_m', 3.0)
        self.declare_parameter('drop_height_m', 1.0)
        self.declare_parameter('arrival_tolerance_m', 0.20)
        self.declare_parameter('hold_time_s', 2.0)
        self.declare_parameter('search_timeout_s', 30.0)
        self.declare_parameter('approach_timeout_s', 120.0)
        self.declare_parameter('pickup_hold_s', 2.0)
        self.declare_parameter('release_hold_s', 1.5)
        self.declare_parameter('approach_goal_timeout_s', 0.5)
        self.declare_parameter('status_timeout_s', 1.0)
        self.declare_parameter('min_marker_hits', 5)
        self.declare_parameter('marker_max_jump_m', 0.75)
        # Later: set True once the IR "object attached" sensor publishes
        # /magnet/attached.
        self.declare_parameter('use_magnet_feedback', False)
        self.declare_parameter('attach_timeout_s', 3.0)
        self.declare_parameter('max_pickup_attempts', 2)
        self.declare_parameter('attach_lost_s', 1.0)
        self.declare_parameter('use_home_marker', True)
        self.declare_parameter('refine_timeout_s', 15.0)
        self.declare_parameter('max_refine_offset_m', 1.0)

        p = self.get_parameter
        self.height = float(p('hover_height_m').value)
        self.drop_height = float(p('drop_height_m').value)
        self.tol = float(p('arrival_tolerance_m').value)
        self.hold_time = float(p('hold_time_s').value)
        self.search_timeout = float(p('search_timeout_s').value)
        self.approach_timeout = float(p('approach_timeout_s').value)
        self.pickup_hold = float(p('pickup_hold_s').value)
        self.release_hold = float(p('release_hold_s').value)
        self.goal_timeout = float(p('approach_goal_timeout_s').value)
        self.status_timeout = float(p('status_timeout_s').value)
        self.min_hits = int(p('min_marker_hits').value)
        self.max_jump = float(p('marker_max_jump_m').value)
        self.use_feedback = bool(p('use_magnet_feedback').value)
        self.attach_timeout = float(p('attach_timeout_s').value)
        self.max_attempts = max(1, int(p('max_pickup_attempts').value))
        self.attach_lost = float(p('attach_lost_s').value)
        self.use_home_marker = bool(p('use_home_marker').value)
        self.refine_timeout = float(p('refine_timeout_s').value)
        self.max_refine_offset = float(p('max_refine_offset_m').value)

        px4_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )

        # Inputs
        self.create_subscription(
            VehicleLocalPosition,
            '/fmu/out/vehicle_local_position_v1',
            self.on_position, px4_qos
        )
        self.create_subscription(
            PointStamped,
            '/aruco/marker_1/position_ned_filtered',
            self.on_drop_marker, 10
        )
        self.create_subscription(
            PointStamped,
            '/aruco/marker_0/position_ned_filtered',
            self.on_home_marker, 10
        )
        self.create_subscription(
            PoseStamped, '/approach/goal', self.on_approach_goal, 10
        )
        self.create_subscription(
            String, '/approach/status', self.on_approach_status, 10
        )
        self.create_subscription(
            Bool, '/magnet/attached', self.on_attached, 10
        )

        # Outputs
        self.goal_pub = self.create_publisher(
            PoseStamped, '/mission/goal', 10
        )
        self.land_pub = self.create_publisher(Bool, '/mission/land', 10)
        self.enable_pub = self.create_publisher(
            Bool, '/approach/enable', 10
        )
        self.magnet_pub = self.create_publisher(
            Bool, '/magnet/enable', 10
        )

        # Sensor / peer state
        self.position = None
        self.approach_goal = None
        self.approach_goal_time = None
        self.approach_status = 'SEARCHING'
        self.approach_status_time = None
        self.attached = False

        # Marker estimates: ID 1 = drop point, ID 0 = home / landing spot
        self.drop = MarkerEstimate(self.min_hits, self.max_jump)
        self.home_marker = MarkerEstimate(self.min_hits, self.max_jump)

        # Mission state
        self.home = None
        self.goal = None
        self.magnet_on = False
        self.approach_enabled = False
        self.after_climb = 'GO_DROP'
        self.attempt = 0
        self.lost_start = None
        self.search_anchor = None
        self.drop_fallback_warned = False
        self.land_sent = False

        self.state = 'WAIT_HOME'
        self.state_start = self.now()
        self.arrival_start = None

        self.create_timer(0.1, self.update)
        self.get_logger().info('Mission manager started.')

    # ------------------------------------------------------------ helpers
    def now(self):
        return self.get_clock().now()

    def elapsed(self, start):
        return (self.now() - start).nanoseconds / 1e9

    def change_state(self, new_state):
        self.state = new_state
        self.state_start = self.now()
        self.arrival_start = None
        self.get_logger().info(f'MISSION STATE: {new_state}')

    def hover_goal(self, north, east):
        return np.array([north, east, -self.height], dtype=float)

    def reached(self, target, hold):
        """True once within tolerance of target for `hold` seconds."""
        err_xy = np.linalg.norm(self.position[:2] - target[:2])
        err_z = abs(self.position[2] - target[2])

        if err_xy <= self.tol and err_z <= self.tol:
            if self.arrival_start is None:
                self.arrival_start = self.now()
            return self.elapsed(self.arrival_start) >= hold

        self.arrival_start = None
        return False

    def status_now(self):
        """Approach status, or SEARCHING if it has gone quiet."""
        if self.approach_status_time is None:
            return 'SEARCHING'
        if self.elapsed(self.approach_status_time) > self.status_timeout:
            return 'SEARCHING'
        return self.approach_status

    def retry_or_abort(self):
        """Pickup failed: try again from hover, or give up."""
        self.attempt += 1

        if self.attempt >= self.max_attempts:
            self.abort(
                f'object not detected after {self.attempt} '
                f'pickup attempt(s)'
            )
            return

        self.get_logger().warning(
            f'Pickup attempt {self.attempt} failed. '
            f'Retrying ({self.attempt + 1}/{self.max_attempts}).'
        )
        self.magnet_on = False
        # Switching approach off then on makes approach_node reset itself.
        self.approach_enabled = False
        # Search again from above the cube, not from home.
        self.search_anchor = self.goal[:2].copy()
        self.after_climb = 'SEARCH'
        self.change_state('CLIMB')

    def carrying(self):
        """True between a successful pickup and the release."""
        return (
            self.state in ('GO_DROP', 'DESCEND_DROP')
            or (self.state == 'CLIMB' and self.after_climb == 'GO_DROP')
        )

    def object_lost(self):
        """Debounced check: IR says nothing is on the magnet while carrying."""
        if not (self.use_feedback and self.carrying()) or self.attached:
            self.lost_start = None
            return False

        if self.lost_start is None:
            self.lost_start = self.now()

        return self.elapsed(self.lost_start) >= self.attach_lost

    def abort(self, reason):
        self.get_logger().error(f'ABORT: {reason}')
        self.magnet_on = False
        self.approach_enabled = False
        self.after_climb = 'RETURN_HOME'
        self.change_state('CLIMB')

    # ---------------------------------------------------------- callbacks
    def on_position(self, msg):
        if msg.xy_valid and msg.z_valid:
            p = np.array([msg.x, msg.y, msg.z], dtype=float)
            if np.all(np.isfinite(p)):
                self.position = p

    def on_approach_goal(self, msg):
        if msg.header.frame_id != 'local_ned':
            return
        g = np.array([
            msg.pose.position.x,
            msg.pose.position.y,
            msg.pose.position.z
        ], dtype=float)
        if np.all(np.isfinite(g)):
            self.approach_goal = g
            self.approach_goal_time = self.now()

    def on_approach_status(self, msg):
        self.approach_status = msg.data
        self.approach_status_time = self.now()

    def on_attached(self, msg):
        self.attached = bool(msg.data)

    @staticmethod
    def marker_sample(msg):
        m = np.array([msg.point.x, msg.point.y, msg.point.z], dtype=float)
        return m if np.all(np.isfinite(m)) else None

    def on_drop_marker(self, msg):
        """Collect ArUco ID 1 samples (the drop location is world-fixed)."""
        if self.state == 'WAIT_HOME':
            return

        m = self.marker_sample(msg)
        if m is not None and self.drop.add(m):
            self.get_logger().info(
                f'Drop marker locked: N={self.drop.position[0]:.2f}, '
                f'E={self.drop.position[1]:.2f}'
            )

    def on_home_marker(self, msg):
        """Collect fresh ArUco ID 0 samples, only while refining home."""
        if self.state != 'HOME_REFINE':
            return

        m = self.marker_sample(msg)
        if m is not None and self.home_marker.add(m):
            self.get_logger().info(
                f'Home marker locked: N={self.home_marker.position[0]:.2f}, '
                f'E={self.home_marker.position[1]:.2f}'
            )

    # -------------------------------------------------------- state logic
    def update(self):
        if self.position is None:
            return

        if self.object_lost():
            self.lost_start = None
            self.abort('object lost while carrying')
            self.publish_outputs()
            return

        s = self.state

        if s == 'WAIT_HOME':
            self.home = self.position.copy()
            self.get_logger().info(
                f'Home captured: N={self.home[0]:.2f}, E={self.home[1]:.2f}'
            )
            self.search_anchor = self.home[:2].copy()
            self.change_state('TAKEOFF')

        elif s == 'TAKEOFF':
            self.goal = self.hover_goal(self.home[0], self.home[1])
            if self.reached(self.goal, self.hold_time):
                self.change_state('SEARCH')

        elif s == 'SEARCH':
            # Hover (over home, or over the cube on a retry) while
            # approach_node looks for the colour.
            self.goal = self.hover_goal(
                self.search_anchor[0], self.search_anchor[1]
            )
            self.approach_enabled = True

            if self.status_now() != 'SEARCHING':
                self.change_state('APPROACH')
            elif self.elapsed(self.state_start) > self.search_timeout:
                self.abort('target colour not found')

        elif s == 'APPROACH':
            self.approach_enabled = True

            # Follow approach_node's goal while it is fresh, else hold.
            if (self.approach_goal_time is not None
                    and self.elapsed(self.approach_goal_time)
                    <= self.goal_timeout):
                self.goal = self.approach_goal.copy()

            if self.status_now() == 'READY':
                self.change_state('PICKUP')
            elif self.elapsed(self.state_start) > self.approach_timeout:
                self.abort('approach timed out')

        elif s == 'PICKUP':
            # Hold position at pickup height, magnet on.
            self.magnet_on = True
            t = self.elapsed(self.state_start)

            if t >= self.pickup_hold:
                if not self.use_feedback or self.attached:
                    self.approach_enabled = False
                    self.after_climb = 'GO_DROP'
                    self.change_state('CLIMB')
                elif t >= self.pickup_hold + self.attach_timeout:
                    self.retry_or_abort()

        elif s == 'CLIMB':
            # Straight up from wherever we are.
            self.goal = self.hover_goal(self.goal[0], self.goal[1])
            if self.reached(self.goal, 0.5):
                self.change_state(self.after_climb)

        elif s == 'GO_DROP':
            if self.drop.position is not None:
                target = self.drop.position
            else:
                target = self.home
                if not self.drop_fallback_warned:
                    self.get_logger().warning(
                        'Drop marker (ID 1) never seen: '
                        'falling back to home as drop point.'
                    )
                    self.drop_fallback_warned = True

            self.goal = self.hover_goal(target[0], target[1])
            if self.reached(self.goal, self.hold_time):
                self.change_state('DESCEND_DROP')

        elif s == 'DESCEND_DROP':
            self.goal = np.array(
                [self.goal[0], self.goal[1], -self.drop_height]
            )
            if self.reached(self.goal, self.hold_time):
                self.change_state('RELEASE')

        elif s == 'RELEASE':
            self.magnet_on = False
            if self.elapsed(self.state_start) >= self.release_hold:
                self.after_climb = 'RETURN_HOME'
                self.change_state('CLIMB')

        elif s == 'RETURN_HOME':
            self.goal = self.hover_goal(self.home[0], self.home[1])
            if self.reached(self.goal, self.hold_time):
                if self.use_home_marker:
                    # Only trust fresh samples taken from this hover.
                    self.home_marker.clear()
                    self.change_state('HOME_REFINE')
                else:
                    self.change_state('LAND')

        elif s == 'HOME_REFINE':
            est = self.home_marker.position
            target = self.home
            refined = False

            if est is not None:
                offset = float(np.linalg.norm(est[:2] - self.home[:2]))
                if offset <= self.max_refine_offset:
                    target = est
                    refined = True
                else:
                    self.get_logger().warning(
                        f'Home marker {offset:.2f} m from remembered home: '
                        f'ignored.',
                        throttle_duration_sec=2.0
                    )

            self.goal = self.hover_goal(target[0], target[1])

            if refined and self.reached(self.goal, self.hold_time):
                self.get_logger().info(
                    f'Centred on home marker '
                    f'({np.linalg.norm(est[:2] - self.home[:2]):.2f} m '
                    f'from remembered home).'
                )
                self.change_state('LAND')
            elif self.elapsed(self.state_start) > self.refine_timeout:
                self.get_logger().warning(
                    'Home marker not usable: landing at remembered home.'
                )
                self.goal = self.hover_goal(self.home[0], self.home[1])
                self.change_state('LAND')

        elif s == 'LAND':
            self.magnet_on = False
            if not self.land_sent:
                self.land_pub.publish(Bool(data=True))
                self.land_sent = True
                self.get_logger().info('Landing requested from PX4.')
            self.change_state('DONE')

        self.publish_outputs()

    def publish_outputs(self):
        if self.goal is not None and self.state != 'DONE':
            msg = PoseStamped()
            msg.header.stamp = self.now().to_msg()
            msg.header.frame_id = 'local_ned'
            msg.pose.position.x = float(self.goal[0])
            msg.pose.position.y = float(self.goal[1])
            msg.pose.position.z = float(self.goal[2])
            msg.pose.orientation.w = 1.0
            self.goal_pub.publish(msg)

        # Level signals: safe defaults if anything restarts.
        self.enable_pub.publish(Bool(data=self.approach_enabled))
        self.magnet_pub.publish(Bool(data=self.magnet_on))


def main(args=None):
    rclpy.init(args=args)
    node = MissionManager()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()