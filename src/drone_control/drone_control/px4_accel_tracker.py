
#!/usr/bin/env python3

import csv
import math
import time
from pathlib import Path

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import (
    QoSProfile,
    ReliabilityPolicy,
    HistoryPolicy,
)

from px4_msgs.msg import (
    OffboardControlMode,
    TrajectorySetpoint,
    VehicleCommand,
    VehicleOdometry,
    VehicleStatus,
    VehicleLandDetected,
)


class AccelTracker(Node):

    def __init__(self):
        super().__init__("px4_accel_tracker")

        # Parameters
        self.declare_parameter("trajectory", "a")
        self.declare_parameter("duration", 20.0)
        self.declare_parameter("kp", 0.8)
        self.declare_parameter("kd", 1.5)
        self.declare_parameter("mass", 2.0)
        self.declare_parameter("gravity", 9.81)
        self.declare_parameter("max_thrust", 40.0)
        self.declare_parameter("takeoff_height", 1.5)
        self.declare_parameter("transition_time", 15.0)
        self.declare_parameter(
            "log_file", "/tmp/px4_trajectory.csv"
        )

        self.case = str(
            self.get_parameter("trajectory").value
        ).lower()

        if self.case not in ("a", "b"):
            raise ValueError("trajectory must be a or b")

        self.duration = float(
            self.get_parameter("duration").value
        )
        self.kp = float(self.get_parameter("kp").value)
        self.kd = float(self.get_parameter("kd").value)
        self.mass = float(self.get_parameter("mass").value)
        self.g = float(self.get_parameter("gravity").value)
        self.maxT = float(self.get_parameter("max_thrust").value)

        self.takeoff_height = float(
            self.get_parameter("takeoff_height").value
        )
        self.transition_time = float(
            self.get_parameter("transition_time").value
        )

        if self.duration <= 0 or self.transition_time <= 0:
            raise ValueError("duration and transition_time must be positive")

        self.max_tilt = math.radians(
            25.0 if self.case == "a" else 43.0
        )

        # ROS 2 publishers
        self.pub_mode = self.create_publisher(
            OffboardControlMode,
            "/fmu/in/offboard_control_mode",
            10
        )

        self.pub_sp = self.create_publisher(
            TrajectorySetpoint,
            "/fmu/in/trajectory_setpoint",
            10
        )

        self.pub_cmd = self.create_publisher(
            VehicleCommand,
            "/fmu/in/vehicle_command_v1",
            10
        )

        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )

        self.create_subscription(
            VehicleOdometry,
            "/fmu/out/vehicle_odometry",
            self.odom_cb,
            qos
        )

        self.create_subscription(
            VehicleStatus,
            "/fmu/out/vehicle_status_v5",
            self.status_cb,
            qos
        )

        self.create_subscription(
            VehicleLandDetected,
            "/fmu/out/vehicle_land_detected",
            self.land_cb,
            qos
        )

        # Vehicle state
        self.p = np.zeros(3)
        self.v = np.zeros(3)
        self.a_meas = np.zeros(3)

        self.v_prev = None
        self.odom_t = None

        self.have_odom = False
        self.have_status = False
        self.have_land = False

        self.armed = False
        self.offboard = False
        self.failsafe = False
        self.accepts_offboard = False
        self.landed = True

        self.yaw = 0.0

        # State machine
        self.state = "WAIT"
        self.state_start = time.monotonic()
        self.last_command_time = 0.0
        self.count = 0

        self.takeoff_target = None
        self.transition_coeff = None
        self.transition_start = None
        self.track_start = None

        self.hold_position = None
        self.landing_command_sent = False

        # CSV
        self.csv_path = Path(
            str(self.get_parameter("log_file").value)
        )
        self.csv_path.parent.mkdir(
            parents=True, exist_ok=True
        )

        self.f = self.csv_path.open("w", newline="")
        self.w = csv.writer(self.f)

        self.w.writerow([
            "phase", "time_s",
            "pd_x", "pd_y", "pd_z",
            "p_x", "p_y", "p_z",
            "vd_x", "vd_y", "vd_z",
            "v_x", "v_y", "v_z",
            "ad_x", "ad_y", "ad_z",
            "acmd_x", "acmd_y", "acmd_z",
            "error_x", "error_y", "error_z",
            "thrust_est_N",
            "landed", "armed", "offboard"
        ])

        self.timer = self.create_timer(0.02, self.loop)

        self.get_logger().info(
            f"Ready: Case {self.case.upper()}, "
            f"duration={self.duration}s"
        )

    # --------------------------------------------------
    # Time
    # --------------------------------------------------

    def ts(self):
        return self.get_clock().now().nanoseconds // 1000

    # --------------------------------------------------
    # PX4 callbacks
    # --------------------------------------------------

    def odom_cb(self, msg):

        pose_ned = getattr(
            VehicleOdometry, "POSE_FRAME_NED", 1
        )
        vel_ned = getattr(
            VehicleOdometry, "VELOCITY_FRAME_NED", 1
        )

        if (
            int(msg.pose_frame) != int(pose_ned)
            or int(msg.velocity_frame) != int(vel_ned)
        ):
            self.get_logger().error(
                "Odometry is not NED. Ignoring message."
            )
            return

        p = np.asarray(msg.position, dtype=float)
        v = np.asarray(msg.velocity, dtype=float)

        now = time.monotonic()

        if self.v_prev is not None and self.odom_t is not None:
            dt = now - self.odom_t
            if dt > 1e-4:
                self.a_meas = (v - self.v_prev) / dt

        self.p = p
        self.v = v
        self.v_prev = v.copy()
        self.odom_t = now

        # PX4 quaternion order: w, x, y, z.
        q = np.asarray(msg.q, dtype=float)

        if len(q) == 4 and np.all(np.isfinite(q)):
            w, x, y, z = q

            self.yaw = math.atan2(
                2.0 * (w * z + x * y),
                1.0 - 2.0 * (y * y + z * z)
            )

        self.have_odom = True

    def status_cb(self, msg):

        self.have_status = True

        self.armed = (
            msg.arming_state
            == VehicleStatus.ARMING_STATE_ARMED
        )

        self.offboard = (
            msg.nav_state
            == VehicleStatus.NAVIGATION_STATE_OFFBOARD
        )

        self.accepts_offboard = bool(
            msg.accepts_offboard_setpoints
        )

        self.failsafe = bool(msg.failsafe)

        self.nav_state = int(msg.nav_state)

    def land_cb(self, msg):

        self.have_land = True
        self.landed = bool(msg.landed)

    # --------------------------------------------------
    # Offboard control mode
    # --------------------------------------------------

    def publish_mode(self, mode):

        msg = OffboardControlMode()
        msg.timestamp = self.ts()

        msg.position = mode == "position"
        msg.velocity = False
        msg.acceleration = mode == "acceleration"

        msg.attitude = False
        msg.body_rate = False

        if hasattr(msg, "thrust_and_torque"):
            msg.thrust_and_torque = False

        if hasattr(msg, "direct_actuator"):
            msg.direct_actuator = False

        self.pub_mode.publish(msg)

    # --------------------------------------------------
    # Position setpoint
    # --------------------------------------------------

    def publish_position_sp(self, position):

        msg = TrajectorySetpoint()
        msg.timestamp = self.ts()

        nan = float("nan")

        msg.position = [
            float(position[0]),
            float(position[1]),
            float(position[2])
        ]

        msg.velocity = [nan, nan, nan]
        msg.acceleration = [nan, nan, nan]
        msg.jerk = [nan, nan, nan]

        msg.yaw = float(self.yaw)
        msg.yawspeed = nan

        self.pub_sp.publish(msg)

    # --------------------------------------------------
    # Acceleration setpoint
    # --------------------------------------------------

    def publish_acceleration_sp(self, acceleration):

        msg = TrajectorySetpoint()
        msg.timestamp = self.ts()

        nan = float("nan")

        msg.position = [nan, nan, nan]
        msg.velocity = [nan, nan, nan]

        msg.acceleration = [
            float(acceleration[0]),
            float(acceleration[1]),
            float(acceleration[2])
        ]

        msg.jerk = [nan, nan, nan]
        msg.yaw = float(self.yaw)
        msg.yawspeed = nan

        self.pub_sp.publish(msg)

    # --------------------------------------------------
    # Vehicle commands
    # --------------------------------------------------

    def command(self, cmd, p1=0.0, p2=0.0):

        msg = VehicleCommand()
        msg.timestamp = self.ts()

        msg.param1 = float(p1)
        msg.param2 = float(p2)

        msg.command = int(cmd)

        msg.target_system = 1
        msg.target_component = 1
        msg.source_system = 1
        msg.source_component = 1

        msg.from_external = True

        self.pub_cmd.publish(msg)

    # --------------------------------------------------
    # Trajectory definitions: NED
    # --------------------------------------------------

    def trajectory(self, t):

        h = self.takeoff_height

        if self.case == "a":

            p = np.array([
                3.0 * np.sin(t),
                3.0 * np.cos(t),
                -0.2 * t - h
            ])

            v = np.array([
                3.0 * np.cos(t),
                -3.0 * np.sin(t),
                -0.2
            ])

            a = np.array([
                -3.0 * np.sin(t),
                -3.0 * np.cos(t),
                0.0
            ])

        else:

            p = np.array([
                4.0 * np.sin(t),
                4.0 * np.sin(t) * np.cos(t),
                -0.4 * t - h
            ])

            v = np.array([
                4.0 * np.cos(t),
                4.0 * np.cos(2.0 * t),
                -0.4
            ])

            a = np.array([
                -4.0 * np.sin(t),
                -8.0 * np.sin(2.0 * t),
                0.0
            ])

        return p, v, a

    # --------------------------------------------------
    # Acceleration limiting
    # --------------------------------------------------

    def thrust_limit(self, a):

        a = np.asarray(a, dtype=float).copy()

        # Limit vertical acceleration.
        a[2] = np.clip(a[2], -1.5, 1.5)

        force_z = self.g - a[2]

        force_xy = np.array([
            -a[0],
            -a[1]
        ])

        max_xy_tilt = (
            force_z * math.tan(self.max_tilt)
        )

        max_accel = self.maxT / self.mass

        max_xy_thrust = math.sqrt(
            max(0.0, max_accel**2 - force_z**2)
        )

        max_xy = min(
            max_xy_tilt,
            max_xy_thrust
        )

        xy_norm = np.linalg.norm(force_xy)

        if xy_norm > max_xy and xy_norm > 1e-8:
            force_xy *= max_xy / xy_norm

        force = np.array([
            force_xy[0],
            force_xy[1],
            force_z
        ])

        thrust = self.mass * np.linalg.norm(force)

        # Convert limited force back to NED acceleration.
        a_limited = np.array([
            -force[0],
            -force[1],
            self.g - force[2]
        ])

        return a_limited, thrust

    # --------------------------------------------------
    # PD acceleration controller
    # --------------------------------------------------

    def control(self, pd, vd, ad):

        ep = pd - self.p
        ev = vd - self.v

        a_raw = (
            ad
            + self.kp * ep
            + self.kd * ev
        )

        acmd, thrust = self.thrust_limit(a_raw)

        return ep, acmd, thrust

    # --------------------------------------------------
    # Quintic transition
    # --------------------------------------------------

    def make_transition(
        self, p0, v0, a0,
        pf, vf, af, duration
    ):

        c0 = p0
        c1 = v0
        c2 = 0.5 * a0

        T = duration

        d = pf - (
            c0 + c1 * T + c2 * T**2
        )

        v_end = vf - (
            c1 + 2.0 * c2 * T
        )

        a_end = af - 2.0 * c2

        matrix = np.array([
            [T**3, T**4, T**5],
            [3*T**2, 4*T**3, 5*T**4],
            [6*T, 12*T**2, 20*T**3]
        ])

        rhs = np.vstack([
            d,
            v_end,
            a_end
        ])

        higher = np.linalg.solve(matrix, rhs)

        return np.vstack([
            c0, c1, c2, higher
        ])

    def evaluate_transition(self, t):

        c = self.transition_coeff

        p = (
            c[0] + c[1]*t + c[2]*t**2
            + c[3]*t**3 + c[4]*t**4 + c[5]*t**5
        )

        v = (
            c[1] + 2*c[2]*t + 3*c[3]*t**2
            + 4*c[4]*t**3 + 5*c[5]*t**4
        )

        a = (
            2*c[2] + 6*c[3]*t
            + 12*c[4]*t**2 + 20*c[5]*t**3
        )

        return p, v, a

    # --------------------------------------------------
    # CSV logging
    # --------------------------------------------------

    def log_data(
        self, phase, t,
        pd, vd, ad, ep,
        acmd, thrust
    ):

        self.w.writerow([
            phase, t,
            *pd, *self.p,
            *vd, *self.v,
            *ad, *acmd,
            *ep,
            thrust,
            int(self.landed),
            int(self.armed),
            int(self.offboard)
        ])

        if self.count % 50 == 0:

            self.f.flush()

            self.get_logger().info(
                f"{phase} | t={t:.1f}s | "
                f"position error={np.linalg.norm(ep):.2f}m | "
                f"thrust estimate={thrust:.1f}N"
            )

    # --------------------------------------------------
    # Landing request
    # --------------------------------------------------

    def request_landing(self):

        if self.state not in (
            "LAND_REQUEST",
            "AUTO_LAND",
            "DONE"
        ):

            self.state = "LAND_REQUEST"
            self.state_start = time.monotonic()

            # Hold the current position while requesting
            # PX4's automatic landing mode.
            self.hold_position = self.p.copy()

            self.last_command_time = 0.0

            self.get_logger().warning(
                "Requesting PX4 Auto Land."
            )

    # --------------------------------------------------
    # Main state machine
    # --------------------------------------------------

    def loop(self):

        self.count += 1

        if not self.have_odom or not self.have_status:
            return

        now = time.monotonic()

        # A failsafe or unexpected mode/arming loss during
        # flight must stop trajectory tracking.
        if (
            self.failsafe
            and self.state not in (
                "LAND_REQUEST", "AUTO_LAND", "DONE"
            )
        ):
            self.get_logger().error(
                "PX4 reports FAILSAFE."
            )
            self.request_landing()

        # ----------------------------------------------
        # WAIT
        # ----------------------------------------------

        if self.state == "WAIT":

            if not self.have_land:
                return

            self.takeoff_target = np.array([
                self.p[0],
                self.p[1],
                self.p[2] - self.takeoff_height
            ])

            self.state = "PRESTREAM"
            self.state_start = now

            self.get_logger().info(
                "Odometry and land detector received. "
                "Preparing position-control Offboard."
            )

        # ----------------------------------------------
        # PRESTREAM
        # ----------------------------------------------

        if self.state == "PRESTREAM":

            self.publish_mode("position")
            self.publish_position_sp(self.takeoff_target)

            if now - self.state_start >= 1.5:

                self.state = "REQUEST_OFFBOARD"
                self.state_start = now
                self.last_command_time = 0.0

            return

        # ----------------------------------------------
        # REQUEST_OFFBOARD
        # ----------------------------------------------

        if self.state == "REQUEST_OFFBOARD":

            self.publish_mode("position")
            self.publish_position_sp(self.takeoff_target)

            if self.offboard:

                self.state = "ARM"
                self.state_start = now
                self.last_command_time = 0.0

                self.get_logger().info(
                    "PX4 confirmed Offboard position mode."
                )

            elif now - self.last_command_time > 1.0:

                self.command(
                    VehicleCommand.VEHICLE_CMD_DO_SET_MODE,
                    1.0,
                    6.0
                )

                self.last_command_time = now

            if now - self.state_start > 15.0:

                self.get_logger().error(
                    "Could not enter Offboard mode."
                )
                self.state = "ERROR"

            return

        # ----------------------------------------------
        # ARM
        # ----------------------------------------------

        if self.state == "ARM":

            self.publish_mode("position")
            self.publish_position_sp(self.takeoff_target)

            if not self.offboard:
                self.state = "REQUEST_OFFBOARD"
                self.state_start = now
                return

            if self.armed:

                self.state = "TAKEOFF"
                self.state_start = now

                self.get_logger().info(
                    "PX4 confirmed armed. "
                    "Position-controlled takeoff started."
                )

            elif now - self.last_command_time > 1.0:

                self.command(
                    VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM,
                    1.0
                )

                self.last_command_time = now

            if now - self.state_start > 15.0:

                self.get_logger().error(
                    "Arming was not confirmed."
                )
                self.state = "ERROR"

            return

        # ----------------------------------------------
        # TAKEOFF
        # ----------------------------------------------

        if self.state == "TAKEOFF":

            if not self.armed or not self.offboard:
                self.request_landing()
                return

            self.publish_mode("position")
            self.publish_position_sp(self.takeoff_target)

            ep = self.takeoff_target - self.p

            self.log_data(
                "TAKEOFF",
                now - self.state_start,
                self.takeoff_target,
                np.zeros(3),
                np.zeros(3),
                ep,
                np.zeros(3),
                0.0
            )

            altitude_reached = (
                abs(ep[2]) < 0.20
            )

            vertical_speed_small = (
                abs(self.v[2]) < 0.30
            )

            detector_airborne = not self.landed

            if (
                altitude_reached
                and vertical_speed_small
                and detector_airborne
            ):

                pf, vf, af = self.trajectory(0.0)

                self.transition_coeff = self.make_transition(
                    self.p.copy(),
                    self.v.copy(),
                    np.zeros(3),
                    pf, vf, af,
                    self.transition_time
                )

                self.transition_start = now
                self.state = "TRANSITION"

                self.get_logger().info(
                    "Takeoff confirmed. Switching to "
                    "acceleration control."
                )

            elif now - self.state_start > 30.0:

                self.get_logger().error(
                    "Takeoff timed out. Requesting landing."
                )
                self.request_landing()

            return

        # ----------------------------------------------
        # TRANSITION
        # ----------------------------------------------

        if self.state == "TRANSITION":

            if not self.armed or not self.offboard:
                self.request_landing()
                return

            self.publish_mode("acceleration")

            t = now - self.transition_start

            pd, vd, ad = self.evaluate_transition(
                min(t, self.transition_time)
            )

            ep, acmd, thrust = self.control(
                pd, vd, ad
            )

            self.publish_acceleration_sp(acmd)

            self.log_data(
                "TRANSITION", t,
                pd, vd, ad, ep,
                acmd, thrust
            )

            if t >= self.transition_time:

                self.track_start = now
                self.state = "TRACK"

                self.get_logger().info(
                    "Transition complete. Tracking trajectory."
                )

            return

        # ----------------------------------------------
        # TRACK
        # ----------------------------------------------

        if self.state == "TRACK":

            if not self.armed or not self.offboard:
                self.request_landing()
                return

            self.publish_mode("acceleration")

            t = now - self.track_start

            if t >= self.duration:
                self.request_landing()
                return

            pd, vd, ad = self.trajectory(t)

            ep, acmd, thrust = self.control(
                pd, vd, ad
            )

            self.publish_acceleration_sp(acmd)

            self.log_data(
                "TRACK", t,
                pd, vd, ad, ep,
                acmd, thrust
            )

            return

        # ----------------------------------------------
        # LAND_REQUEST
        # ----------------------------------------------

        if self.state == "LAND_REQUEST":

            # Position hold while PX4 changes to Auto Land.
            self.publish_mode("position")
            self.publish_position_sp(self.hold_position)

            if self.nav_state == VehicleStatus.NAVIGATION_STATE_AUTO_LAND:

                self.state = "AUTO_LAND"

                self.get_logger().info(
                    "PX4 confirmed Auto Land. "
                    "Handing over control."
                )

                return

            if not self.armed:

                self.state = "DONE"
                self.f.flush()

                self.get_logger().info(
                    "Vehicle disarmed."
                )
                return

            if now - self.last_command_time > 1.0:

                self.command(
                    VehicleCommand.VEHICLE_CMD_NAV_LAND
                )

                self.last_command_time = now

            if now - self.state_start > 15.0:

                self.get_logger().error(
                    "PX4 did not confirm Auto Land. "
                    "Continuing position hold; do not terminate node."
                )

            return

        # ----------------------------------------------
        # AUTO_LAND
        # ----------------------------------------------

        if self.state == "AUTO_LAND":

            # PX4 now owns landing. Do not publish conflicting
            # Offboard setpoints or heartbeat.
            if not self.armed and self.landed:

                self.state = "DONE"
                self.f.flush()

                self.get_logger().info(
                    f"Landing complete. Log: {self.csv_path}"
                )

            return

        # ----------------------------------------------
        # DONE / ERROR
        # ----------------------------------------------

        if self.state in ("DONE", "ERROR"):
            return

    # --------------------------------------------------
    # Cleanup
    # --------------------------------------------------

    def destroy_node(self):

        if hasattr(self, "f") and not self.f.closed:
            self.f.flush()
            self.f.close()

        super().destroy_node()


def main(args=None):

    rclpy.init(args=args)

    node = AccelTracker()

    try:

        rclpy.spin(node)

    except KeyboardInterrupt:

        node.get_logger().warning(
            "Keyboard interrupt received."
        )

        if node.armed:
            node.request_landing()

            deadline = time.monotonic() + 90.0

            while (
                rclpy.ok()
                and node.state not in ("DONE",)
                and time.monotonic() < deadline
            ):
                rclpy.spin_once(
                    node,
                    timeout_sec=0.1
                )

    finally:

        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
