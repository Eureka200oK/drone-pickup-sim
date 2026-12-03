# Colour-Based Pick-and-Drop Drone

Autonomous drone that finds an object by **colour**, picks it up with an electromagnet, carries it to a drop marker, releases it, returns home and lands. Built with **PX4**, **ROS 2 Humble**, **Gazebo**, OpenCV and ArUco markers.

Status: complete mission validated in simulation. Hardware target: Jetson Xavier, ZED 2i camera, Cube Orange, D4184 relay module driving the electromagnet.

## Mission

```
TAKEOFF -> SEARCH -> APPROACH -> PICKUP -> CLIMB -> GO_DROP
        -> DESCEND_DROP -> RELEASE -> CLIMB -> RETURN_HOME -> HOME_REFINE -> LAND
```

| Stage | What happens |
|---|---|
| Takeoff / search | Hover over home while the colour detector looks for the target. |
| Approach | Fly above the object, hold alignment, descend in 0.25 m steps, re-aligning after each step. The magnet (not the drone's centre) is aligned over the object. |
| Final descent | When the object leaves the camera's view, the last good position is locked and the descent finishes without the camera. |
| Pickup | Magnet on. If the IR sensor is enabled and nothing is detected, retry (default: one retry), then abort. |
| Carry | If the IR signal is lost while carrying, abort: magnet off, return home, land. |
| Drop | Fly to ArUco marker 1, descend to the drop height, magnet off. |
| Return | Fly home, re-centre on ArUco marker 0, land. Falls back to the remembered home if the marker is not usable. |

Object identification is colour-based (HSV segmentation). ArUco markers are only navigation references: **ID 0** = home / landing spot, **ID 1** = drop location.

## Architecture

```
camera -> color_detector -> target_localizer -> /target/position_ned
                                                       |
                                                 approach_node  <---- /approach/enable
                                                       |  /approach/goal, /approach/status
                                                       v
camera -> aruco_detector -> aruco_localizer -> coordinate_transformer
                                   (/aruco/marker_N/position_ned_filtered)
                                                       |
                                                mission_manager ----> /magnet/enable -> magnet_controller
                                                       |
                                                 /mission/goal
                                                       v
                                              offboard_commander -> PX4
```

`mission_manager` owns the mission sequence and is the only source of `/mission/goal`. `offboard_commander` is the only node that publishes PX4 trajectory setpoints.

## Nodes

| Node | Role |
|---|---|
| `color_detector` | HSV colour segmentation of the camera image; publishes `/vision/detections`. |
| `target_localizer` | Projects the detection onto the ground plane from the camera's true position and converts to PX4 local NED; publishes `/target/position_ned`. |
| `aruco_detector` / `aruco_localizer` | Detect markers and estimate their pose. |
| `coordinate_transformer` | Transforms marker poses to local NED and filters them. |
| `px4_tf_broadcaster` / `camera_tf_broadcaster` | TF tree for the vehicle and camera (camera mounting read from the config). |
| `approach_node` | Filters the target, aligns the magnet over it, descends; reports `SEARCHING / ALIGNING / DESCENDING / READY`. |
| `mission_manager` | Mission state machine, magnet, retry and drop-detection logic. |
| `magnet_controller` | Turns `/magnet/enable` into a simulated or real (Jetson GPIO) output. |
| `offboard_commander` | PX4 Offboard setpoint streaming, optional arming (simulation), landing. Its setpoint follows the vehicle until Offboard is active. |

## Requirements

- Ubuntu 22.04, ROS 2 Humble
- PX4-Autopilot (SITL with Gazebo) and `px4_msgs` built in the same workspace
- Micro XRCE-DDS Agent
- Python: `numpy`, `opencv-python`; ROS packages `cv_bridge`, `vision_msgs`, `tf2_ros`, `tf2_geometry_msgs`
- Hardware only: `zed-ros2-wrapper`, `Jetson.GPIO` (`pip install Jetson.GPIO`)

## Build

```bash
cd ~/drone_ws
colcon build --packages-select drone_control --symlink-install
source install/setup.bash
```

## Run in simulation

1. Generate the Gazebo world (coloured cubes and ArUco markers). Place both marker PNGs in `tools/` first.
   ```bash
   python3 tools/make_world.py
   ```
2. Start PX4 SITL with the `pickup` world (`PX4_GZ_WORLD=pickup`) and a downward-facing camera vehicle. Bridge `/camera/image_raw` and `/camera/camera_info` into ROS 2.
3. Start the DDS agent:
   ```bash
   MicroXRCEAgent udp4 -p 8888
   ```
4. Launch the full mission:
   ```bash
   ros2 launch drone_control simulation.launch.py \
     target_color:=blue \
     enable_navigation:=true \
     enable_px4_control:=true \
     enable_auto_arm:=true
   ```

`enable_auto_arm` is for simulation only.

### Simulation launch arguments

| Argument | Default | Description |
|---|---|---|
| `target_color` | `blue` | `red`, `green`, `blue` or `yellow`. |
| `enable_navigation` | `false` | Start `approach_node`, `magnet_controller` and `mission_manager`. |
| `enable_px4_control` | `false` | Start `offboard_commander`. |
| `enable_auto_arm` | `false` | Let the commander arm and enter Offboard (simulation only). |
| `min_height_m` | `1.0` | Height at pickup. |
| `drop_height_m` | `1.0` | Height at which the object is released. |
| `use_magnet_feedback` | `false` | Require the IR "attached" signal after pickup and while carrying. |
| `sim_report_attached` | `false` | Fake the IR signal from the magnet state. |

## Hardware

### Setup

- **Config:** `drone_control/hardware_config.py` holds the camera and magnet mounting (body frame FRD, origin at the flight controller), cube size and camera topics. Check every line marked `CONFIRM` / `VERIFY`.
- **Cube link:** Jetson UART to Cube TELEM2 (TX/RX crossed, common ground, 3.3 V). In PX4 set `UXRCE_DDS_CFG` = TELEM 2, `SER_TEL2_BAUD` = 921600, `MAV_1_CONFIG` = Disabled. Find the Jetson port with `ls /dev/ttyTHS*`; free it from the serial console and add your user to `dialout`.
- **Magnet:** D4184 relay module driven by a Jetson GPIO pin (`magnet_gpio_pin`, 40-pin header numbering). Keep a flyback diode across the magnet and check that the module accepts a 3.3 V trigger.
- **Attach sensor (optional):** an IR sensor publishing `std_msgs/Bool` on `/magnet/attached`, used with `use_magnet_feedback:=true`.
- **RC transmitter:** assign a switch to Offboard mode in QGroundControl so you can take over at any time.

### Hardware launch

`hardware.launch.py` sets `DRONE_ENV=hardware` and is **perception-only by default**. There is no auto-arm: arm with the transmitter and switch to Offboard yourself.

```bash
# 1. Perception only
ros2 launch drone_control hardware.launch.py target_color:=blue

# 2. Full mission
ros2 launch drone_control hardware.launch.py \
  target_color:=blue enable_navigation:=true enable_px4_control:=true \
  magnet_gpio_pin:=<header pin>
```

| Argument | Default | Description |
|---|---|---|
| `enable_navigation` | `false` | Start approach, magnet and mission nodes. Refuses to start while `magnet_gpio_pin` is unset (unless `use_magnet_gpio:=false`). |
| `enable_px4_control` | `false` | Start the offboard commander. |
| `hover_height_m` | `3.0` | Mission hover height. |
| `min_height_m` | `0.280` | Flight-controller height at pickup (cube height + magnet drop + margin). |
| `blind_height_m` | `0.45` | Below this the cube is out of the camera's view; finish the descent from the locked position. |
| `drop_height_m` | `1.0` | Release height over the drop marker. |
| `max_speed_mps` | `0.5` | Commander speed limit. |
| `use_magnet_gpio` / `magnet_gpio_pin` | `true` / `0` | Relay output. |
| `use_magnet_feedback` | `false` | Require the IR attached signal. |
| `start_dds_agent` | `true` | Run `MicroXRCEAgent serial` on the UART. |
| `uart_device` / `uart_baud` | `/dev/ttyTHS0` / `921600` | Jetson UART to Cube TELEM2. |
| `start_zed` / `zed_camera_model` | `true` / `zed2i` | ZED driver. |

### Bring-up order

1. **Link (props off):** start the agent and confirm `ros2 topic list | grep fmu`.
2. **Camera:** run the perception-only launch. Hold a hand in front of the drone's nose; it must appear at the top of the image (otherwise set `CAMERA_YAW_DEG`). Compare `/target/position_ned` and the marker topics with tape-measured positions.
3. **Magnet (props off):**
   ```bash
   ros2 run drone_control magnet_controller --ros-args -p use_gpio:=true -p gpio_pin:=<pin>
   ros2 topic pub --once /magnet/enable std_msgs/Bool "data: true"
   ```
   Measure the pin at rest: it must read low.
4. **Hover:** manual flight outdoors with GPS lock, navigation off.
5. **Mission:** start with the drone on the ground at its home marker (home is captured at launch). Use a low `hover_height_m` and a soft surface first. Arm with the transmitter, take off, then switch to Offboard.
6. Tune `blind_height_m`: if `Target lost` appears before `Target locked` during the descent, raise it.

Plain GPS limits how precisely the last centimetres of the pickup can be repeated; if pickups miss, improve the position estimate (for example RTK or visual odometry) before changing the code.

## Repository layout

```
drone_ws/
├── src/drone_control/
│   ├── drone_control/          # ROS 2 nodes and config modules
│   ├── launch/                 # simulation.launch.py, hardware.launch.py
│   ├── package.xml
│   └── setup.py
├── tools/                      # make_world.py and ArUco marker PNGs
├── README.md
└── .gitignore
```

## License

MIT