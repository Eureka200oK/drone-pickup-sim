import math
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from px4_msgs.msg import OffboardControlMode, TrajectorySetpoint, VehicleCommand, VehicleLocalPosition

NAN = float('nan')

class OffboardHover(Node):
    def __init__(self):
        super().__init__('offboard_hover')
        qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         history=HistoryPolicy.KEEP_LAST, depth=1)
        self.mode_pub = self.create_publisher(OffboardControlMode, '/fmu/in/offboard_control_mode', qos)
        self.sp_pub = self.create_publisher(TrajectorySetpoint, '/fmu/in/trajectory_setpoint', qos)
        self.cmd_pub = self.create_publisher(VehicleCommand, '/fmu/in/vehicle_command_v1', qos)
        self.create_subscription(VehicleLocalPosition, '/fmu/out/vehicle_local_position_v1',
                                 self.on_pos, qos)
        self.target = [0.0, 0.0, -3.0]      # north, east, down (NED): -3 means 3 m up
        self.count = 0
        self.last_log = 0
        self.create_timer(0.05, self.tick)  # 20 Hz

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
        if self.count - self.last_log >= 40:   # log about every 2 s
            self.last_log = self.count
            self.get_logger().info(f'pos N={msg.x:.2f} E={msg.y:.2f} D={msg.z:.2f}')

    def tick(self):
        mode = OffboardControlMode()
        mode.position = True
        mode.velocity = False
        mode.acceleration = False
        mode.attitude = False
        mode.body_rate = False
        mode.timestamp = self.now_us()
        self.mode_pub.publish(mode)

        sp = TrajectorySetpoint()
        sp.position = [float(v) for v in self.target]
        sp.velocity = [NAN, NAN, NAN]
        sp.acceleration = [NAN, NAN, NAN]
        sp.yaw = 0.0
        sp.timestamp = self.now_us()
        self.sp_pub.publish(sp)

        if self.count == 20:    # stream for 1 s first, then switch mode and arm
            self.send_cmd(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1.0, 6.0)
            self.send_cmd(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0)
            self.get_logger().info('Sent offboard mode + arm')
        self.count += 1

def main():
    rclpy.init()
    node = OffboardHover()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()