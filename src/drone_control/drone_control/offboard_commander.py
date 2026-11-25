import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from geometry_msgs.msg import PoseStamped
from px4_msgs.msg import (OffboardControlMode, TrajectorySetpoint, VehicleCommand,
                          VehicleLocalPosition, VehicleStatus)

NAN = float('nan')


class OffboardCommander(Node):
    def __init__(self):
        super().__init__('offboard_commander')
        self.declare_parameter('max_speed_mps', 1.0)
        self.declare_parameter('hover_height_m', 3.0)

        qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         history=HistoryPolicy.KEEP_LAST, depth=1)
        self.mode_pub = self.create_publisher(OffboardControlMode, '/fmu/in/offboard_control_mode', qos)
        self.sp_pub = self.create_publisher(TrajectorySetpoint, '/fmu/in/trajectory_setpoint', qos)
        self.cmd_pub = self.create_publisher(VehicleCommand, '/fmu/in/vehicle_command_v1', qos)
        self.create_subscription(VehicleLocalPosition, '/fmu/out/vehicle_local_position_v1', self.on_pos, qos)
        self.create_subscription(VehicleStatus, '/fmu/out/vehicle_status_v5', self.on_status, qos)
        self.create_subscription(PoseStamped, '/mission/goal', self.on_goal, 10)

        self.dt = 0.05
        self.pos = None
        self.sp = None                      # the setpoint we are currently commanding (N, E, D)
        self.goal = np.array([0.0, 0.0, -self.get_parameter('hover_height_m').value])
        self.armed = False
        self.offboard = False
        self.count = 0
        self.create_timer(self.dt, self.tick)

    def now_us(self):
        return int(self.get_clock().now().nanoseconds / 1000)

    def send_cmd(self, command, p1=0.0, p2=0.0):
        m = VehicleCommand()
        m.command = command
        m.param1 = p1
        m.param2 = p2
        m.target_system = 1
        m.target_component = 1
        m.source_system = 1
        m.source_component = 1
        m.from_external = True
        m.timestamp = self.now_us()
        self.cmd_pub.publish(m)

    def on_pos(self, msg):
        if msg.xy_valid and msg.z_valid:
            self.pos = np.array([msg.x, msg.y, msg.z])
            if self.sp is None:
                self.sp = self.pos.copy()

    def on_status(self, msg):
        self.armed = (msg.arming_state == VehicleStatus.ARMING_STATE_ARMED)
        self.offboard = (msg.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD)

    def on_goal(self, msg):
        p = msg.pose.position
        self.goal = np.array([p.x, p.y, p.z])

    def tick(self):
        if self.sp is None:
            return                          # wait for the first position

        # Move the commanded setpoint toward the goal, at a limited speed.
        delta = self.goal - self.sp
        dist = float(np.linalg.norm(delta))
        step = self.get_parameter('max_speed_mps').value * self.dt
        if dist <= step:
            self.sp = self.goal.copy()
        else:
            self.sp = self.sp + delta / dist * step

        mode = OffboardControlMode()
        mode.position = True
        mode.velocity = False
        mode.acceleration = False
        mode.attitude = False
        mode.body_rate = False
        mode.timestamp = self.now_us()
        self.mode_pub.publish(mode)

        sp = TrajectorySetpoint()
        sp.position = [float(v) for v in self.sp]
        sp.velocity = [NAN, NAN, NAN]
        sp.acceleration = [NAN, NAN, NAN]
        sp.yaw = 0.0
        sp.timestamp = self.now_us()
        self.sp_pub.publish(sp)

        if self.count >= 20 and self.count % 20 == 0 and not (self.armed and self.offboard):
            self.send_cmd(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1.0, 6.0)
            self.send_cmd(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0)
            self.get_logger().info(f'Retrying offboard+arm (armed={self.armed}, offboard={self.offboard})')
        self.count += 1

        self.get_logger().info(
            f'goal N={self.goal[0]:.2f} E={self.goal[1]:.2f} D={self.goal[2]:.2f} | '
            f'pos N={self.pos[0]:.2f} E={self.pos[1]:.2f} D={self.pos[2]:.2f}',
            throttle_duration_sec=2.0)


def main():
    rclpy.init()
    rclpy.spin(OffboardCommander())