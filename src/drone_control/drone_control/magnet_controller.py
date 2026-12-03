import rclpy

from rclpy.node import Node
from rclpy.qos import (
    QoSProfile, ReliabilityPolicy,
    DurabilityPolicy, HistoryPolicy
)

from std_msgs.msg import Bool
from px4_msgs.msg import VehicleCommand

# MAVLink MAV_CMD_DO_SET_ACTUATOR
CMD_DO_SET_ACTUATOR = 187


class MagnetController(Node):
    """Turns the /magnet/enable level into a real (or simulated) magnet.

    Simulation (default): only logs changes. If `sim_report_attached` is
    true it also publishes /magnet/attached = enabled, so the mission's
    IR-feedback path can be tested without hardware.

    Hardware (`use_px4_actuator:=true`): drives the D4184 relay input
    from a Cube AUX output using DO_SET_ACTUATOR. In PX4 set that AUX
    output's function to "Offboard Actuator Set <n>" and match
    `actuator_index` (1-6). ON -> on_value, OFF -> off_value (-1..1).

    Later: replace the sim report with the real IR sensor reading.
    """

    def __init__(self):
        super().__init__('magnet_controller')

        self.declare_parameter('use_px4_actuator', False)
        self.declare_parameter('actuator_index', 1)
        self.declare_parameter('on_value', 1.0)
        self.declare_parameter('off_value', -1.0)
        self.declare_parameter('sim_report_attached', False)

        p = self.get_parameter
        self.use_px4 = bool(p('use_px4_actuator').value)
        self.index = int(p('actuator_index').value)
        self.on_value = float(p('on_value').value)
        self.off_value = float(p('off_value').value)
        self.sim_report = bool(p('sim_report_attached').value)

        if not 1 <= self.index <= 6:
            raise ValueError('actuator_index must be 1..6')

        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )

        self.create_subscription(
            Bool, '/magnet/enable', self.on_enable, 10
        )
        self.attached_pub = self.create_publisher(
            Bool, '/magnet/attached', 10
        )
        self.cmd_pub = self.create_publisher(
            VehicleCommand, '/fmu/in/vehicle_command_v1', qos
        )

        self.enabled = False
        self.last_logged = None

        # Re-send the level so a restart or a dropped command can't
        # leave the magnet in the wrong state.
        self.create_timer(0.2, self.tick)

        self.get_logger().info(
            f'Magnet controller started (PX4 actuator output: '
            f'{self.use_px4}).'
        )

    def on_enable(self, msg):
        self.enabled = bool(msg.data)

    def send_actuator(self, value):
        msg = VehicleCommand()
        msg.command = CMD_DO_SET_ACTUATOR

        params = [float('nan')] * 6
        params[self.index - 1] = float(value)
        msg.param1, msg.param2, msg.param3 = params[0], params[1], params[2]
        msg.param4, msg.param5, msg.param6 = params[3], params[4], params[5]
        msg.param7 = 0.0

        msg.target_system = 1
        msg.target_component = 1
        msg.source_system = 1
        msg.source_component = 1
        msg.from_external = True
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)

        self.cmd_pub.publish(msg)

    def tick(self):
        if self.enabled != self.last_logged:
            self.get_logger().info(
                f'MAGNET {"ON" if self.enabled else "OFF"}'
            )
            self.last_logged = self.enabled

        if self.use_px4:
            self.send_actuator(
                self.on_value if self.enabled else self.off_value
            )

        if self.sim_report:
            self.attached_pub.publish(Bool(data=self.enabled))


def main(args=None):
    rclpy.init(args=args)
    node = MagnetController()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()