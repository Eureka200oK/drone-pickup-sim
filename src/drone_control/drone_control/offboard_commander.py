import numpy as np
import rclpy

from rclpy.node import Node
from rclpy.qos import (
    QoSProfile, ReliabilityPolicy,
    DurabilityPolicy, HistoryPolicy
)

from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Bool

from px4_msgs.msg import (
    OffboardControlMode,
    TrajectorySetpoint,
    VehicleCommand,
    VehicleLocalPosition,
    VehicleStatus
)

NAN = float('nan')


class OffboardCommander(Node):

    def __init__(self):
        super().__init__('offboard_commander')

        self.declare_parameter('max_speed_mps', 0.7)
        self.declare_parameter('enable_auto_arm', False)

        self.max_speed = float(
            self.get_parameter('max_speed_mps').value
        )
        self.auto_arm = bool(
            self.get_parameter('enable_auto_arm').value
        )

        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )

        self.mode_pub = self.create_publisher(
            OffboardControlMode,
            '/fmu/in/offboard_control_mode',
            qos
        )

        self.sp_pub = self.create_publisher(
            TrajectorySetpoint,
            '/fmu/in/trajectory_setpoint',
            qos
        )

        self.cmd_pub = self.create_publisher(
            VehicleCommand,
            '/fmu/in/vehicle_command_v1',
            qos
        )

        self.create_subscription(
            VehicleLocalPosition,
            '/fmu/out/vehicle_local_position_v1',
            self.position_callback,
            qos
        )

        self.create_subscription(
            VehicleStatus,
            '/fmu/out/vehicle_status_v5',
            self.status_callback,
            qos
        )

        self.create_subscription(
            PoseStamped,
            '/mission/goal',
            self.goal_callback,
            10
        )

        self.create_subscription(
            Bool,
            '/mission/land',
            self.land_callback,
            10
        )

        self.position = None
        self.setpoint = None
        self.goal = None

        self.armed = False
        self.offboard = False
        self.land_requested = False
        self.land_command_sent = False
        self.finished = False

        self.count = 0
        self.dt = 0.05

        self.create_timer(self.dt, self.tick)

        self.get_logger().info(
            f'Offboard commander started. '
            f'Auto-arm enabled: {self.auto_arm}'
        )

    def now_us(self):
        return int(self.get_clock().now().nanoseconds / 1000)

    def send_command(self, command, p1=0.0, p2=0.0):
        msg = VehicleCommand()

        msg.command = command
        msg.param1 = float(p1)
        msg.param2 = float(p2)

        msg.target_system = 1
        msg.target_component = 1
        msg.source_system = 1
        msg.source_component = 1
        msg.from_external = True
        msg.timestamp = self.now_us()

        self.cmd_pub.publish(msg)

    def position_callback(self, msg):
        if msg.xy_valid and msg.z_valid:
            p = np.array([msg.x, msg.y, msg.z], dtype=float)

            if np.all(np.isfinite(p)):
                self.position = p

                if self.setpoint is None:
                    self.setpoint = p.copy()
                    self.goal = p.copy()

    def status_callback(self, msg):
        self.armed = (
            msg.arming_state == VehicleStatus.ARMING_STATE_ARMED
        )

        self.offboard = (
            msg.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD
        )

    def goal_callback(self, msg):
        if msg.header.frame_id != 'local_ned':
            self.get_logger().error(
                f'Rejected goal with frame: {msg.header.frame_id}'
            )
            return

        p = msg.pose.position

        new_goal = np.array([p.x, p.y, p.z], dtype=float)

        if np.all(np.isfinite(new_goal)):
            self.goal = new_goal

    def land_callback(self, msg):
        if msg.data:
            self.land_requested = True
            # Never re-arm / re-enter Offboard after the mission is over.
            self.auto_arm = False

    def publish_setpoints(self):

        mode = OffboardControlMode()
        mode.position = True
        mode.velocity = False
        mode.acceleration = False
        mode.attitude = False
        mode.body_rate = False
        mode.timestamp = self.now_us()

        self.mode_pub.publish(mode)

        sp = TrajectorySetpoint()
        sp.position = [float(v) for v in self.setpoint]
        sp.velocity = [NAN, NAN, NAN]
        sp.acceleration = [NAN, NAN, NAN]
        sp.yaw = NAN
        sp.timestamp = self.now_us()

        self.sp_pub.publish(sp)

    def tick(self):

        if self.position is None or self.setpoint is None:
            return

        # Once PX4 has left Offboard for landing, stay out of its way.
        if self.land_command_sent and not self.offboard:
            self.finished = True

        if self.finished:
            return

        if self.land_requested and not self.offboard:
            return

        # Until Offboard is actually active, follow the vehicle. Engaging
        # Offboard (e.g. from the RC switch) then starts from where the
        # vehicle is, instead of jumping to a setpoint that ran ahead.
        if not self.offboard and not self.land_requested:
            self.setpoint = self.position.copy()

        # Move setpoint gradually towards the current mission goal
        # (only while Offboard is active).
        elif self.goal is not None and not self.land_requested:

            delta = self.goal - self.setpoint
            distance = float(np.linalg.norm(delta))
            step = self.max_speed * self.dt

            if distance <= step:
                self.setpoint = self.goal.copy()
            elif distance > 0.0:
                self.setpoint += (delta / distance) * step

        # Maintain the Offboard heartbeat and trajectory setpoint.
        self.publish_setpoints()

        # PX4 needs a stream of setpoints before entering Offboard.
        if self.auto_arm and self.count >= 20 and self.count % 20 == 0:
            if not self.offboard:
                self.send_command(
                    VehicleCommand.VEHICLE_CMD_DO_SET_MODE,
                    1.0, 6.0
                )

            if not self.armed:
                self.send_command(
                    VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM,
                    1.0
                )

        # Request PX4's land mode once the mission manager requests it.
        if self.land_requested and not self.land_command_sent:
            self.send_command(
                VehicleCommand.VEHICLE_CMD_NAV_LAND
            )
            self.land_command_sent = True
            self.get_logger().info('PX4 NAV_LAND command sent.')

        self.count += 1

        if self.count % 40 == 0:
            self.get_logger().info(
                f'Position NED: {self.position.round(2)} | '
                f'Setpoint: {self.setpoint.round(2)} | '
                f'Armed={self.armed}, Offboard={self.offboard}'
            )


def main(args=None):
    rclpy.init(args=args)
    node = OffboardCommander()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()