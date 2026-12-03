import rclpy

from rclpy.node import Node
from std_msgs.msg import Bool


class MagnetController(Node):
    """Turns the /magnet/enable level into a real (or simulated) magnet.

    Simulation (default): only logs changes. If `sim_report_attached` is
    true it also publishes /magnet/attached = enabled, so the mission's
    IR-feedback path can be tested without hardware.

    Hardware (`use_gpio:=true`): drives the D4184 relay module from a
    Jetson 40-pin header GPIO (Jetson.GPIO, BOARD pin numbering).
    HIGH = magnet on when `active_high` is true. `gpio_pin` has no
    default: hardware mode refuses to start until a real pin is set.

    The output starts OFF and is set OFF again when the node exits.
    If /magnet/enable stops arriving, the last state is held.
    """

    def __init__(self):
        super().__init__('magnet_controller')

        self.declare_parameter('use_gpio', False)
        self.declare_parameter('gpio_pin', 0)          # BOARD pin, 0 = not set
        self.declare_parameter('active_high', True)
        self.declare_parameter('sim_report_attached', False)

        p = self.get_parameter
        self.use_gpio = bool(p('use_gpio').value)
        self.pin = int(p('gpio_pin').value)
        self.active_high = bool(p('active_high').value)
        self.sim_report = bool(p('sim_report_attached').value)

        self.gpio = None
        if self.use_gpio:
            if self.pin <= 0:
                raise RuntimeError(
                    'use_gpio:=true but gpio_pin is not set. Pass the '
                    '40-pin header number the relay signal is wired to.'
                )
            try:
                import Jetson.GPIO as GPIO
            except ImportError as exc:
                raise RuntimeError(
                    'use_gpio:=true needs the Jetson.GPIO package '
                    '(pip install Jetson.GPIO) and GPIO permissions.'
                ) from exc

            self.gpio = GPIO
            self.on_level = GPIO.HIGH if self.active_high else GPIO.LOW
            self.off_level = GPIO.LOW if self.active_high else GPIO.HIGH

            GPIO.setmode(GPIO.BOARD)
            GPIO.setup(self.pin, GPIO.OUT, initial=self.off_level)

        self.create_subscription(
            Bool, '/magnet/enable', self.on_enable, 10
        )
        self.attached_pub = self.create_publisher(
            Bool, '/magnet/attached', 10
        )

        self.enabled = False
        self.last_logged = None

        # Re-assert the level so a glitch can't leave the magnet in the
        # wrong state.
        self.create_timer(0.2, self.tick)

        where = f'GPIO BOARD pin {self.pin}' if self.use_gpio else 'simulation'
        self.get_logger().info(f'Magnet controller started ({where}).')

    def on_enable(self, msg):
        self.enabled = bool(msg.data)

    def tick(self):
        if self.enabled != self.last_logged:
            self.get_logger().info(
                f'MAGNET {"ON" if self.enabled else "OFF"}'
            )
            self.last_logged = self.enabled

        if self.gpio is not None:
            self.gpio.output(
                self.pin,
                self.on_level if self.enabled else self.off_level
            )

        if self.sim_report:
            self.attached_pub.publish(Bool(data=self.enabled))

    def release_hardware(self):
        """Leave the output OFF and release the pin."""
        if self.gpio is not None:
            try:
                self.gpio.output(self.pin, self.off_level)
                self.gpio.cleanup(self.pin)
            except Exception as exc:  # noqa: BLE001
                self.get_logger().error(f'GPIO cleanup failed: {exc}')
            self.gpio = None


def main(args=None):
    rclpy.init(args=args)
    node = MagnetController()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.release_hardware()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()