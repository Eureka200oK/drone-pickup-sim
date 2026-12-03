# Colour-Based Pick-and-Drop Drone

Autonomous drone that finds an object by **colour**, picks it up with an electromagnet, carries it to a drop marker, releases it, returns home and lands. Built with **PX4**, **ROS 2 Humble**, **Gazebo**, OpenCV and ArUco markers.

Status: complete mission validated in simulation. Hardware integration (ZED 2i camera, D4184 relay, IR attach sensor) is the next stage.

## Mission

```
TAKEOFF -> SEARCH -> APPROACH -> PICKUP -> CLIMB -> GO_DROP
        -> DESCEND_DROP -> RELEASE -> CLIMB -> RETURN_HOME -> HOME_REFINE -> LAND
```

| Stage | What happens |
|---|---|
| Takeoff / search | Hover at 3 m over home while the colour detector looks for the target. |
| Approach | Fly above the object, hold alignment, descend in 0.25 m steps, re-aligning after each step. |
| Pickup | Magnet on. If the IR sensor is enabled and nothing is detected, retry (default: one retry), then abort. |
| Carry | If the IR signal is lost while carrying, abort: magnet off, return home, land. |
| Drop | Fly to ArUco marker 1, descend to the drop height, magnet off. |
| Return | Fly home, re-centre on ArUco marker 0, land. Falls back to the remembered home if the marker is not usable. |

Object identification is colour-based (HSV segmentation). ArUco markers are used only as navigation references: **ID 0** = home / landing spot, **ID 1** = drop location.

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
| `color_detector` | HSV colour segmentation of `/camera/image_raw`; publishes `/vision/detections`. |
| `target_localizer` | Projects the detection onto the ground plane and converts to PX4 local NED; publishes `/target/position_ned`. |
| `aruco_detector` / `aruco_localizer` | Detect markers and estimate their pose. |
| `coordinate_transformer` | Transforms marker poses to local NED and filters them. |
| `px4_tf_broadcaster` / `camera_tf_broadcaster` | TF tree for the vehicle and camera. |
| `approach_node` | Filters the target, aligns, descends; reports `SEARCHING / ALIGNING / DESCENDING / READY`. |
| `mission_manager` | Mission state machine, magnet and retry logic. |
| `magnet_controller` | Turns `/magnet/enable` into a simulated or real (relay) output. |
| `offboard_commander` | PX4 Offboard mode, arming (optional), setpoint streaming, landing. |

## Requirements

- Ubuntu 22.04, ROS 2 Humble
- PX4-Autopilot (SITL with Gazebo) and `px4_msgs` built in the same workspace
- Micro XRCE-DDS Agent
- Python: `numpy`, `opencv-python`; ROS packages `cv_bridge`, `vision_msgs`, `tf2_ros`, `tf2_geometry_msgs`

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

`enable_auto_arm` is for simulation only. Do not use it on a real vehicle.

## Launch arguments

| Argument | Default | Description |
|---|---|---|
| `target_color` | `blue` | `red`, `green`, `blue` or `yellow`. |
| `enable_navigation` | `false` | Start `approach_node`, `magnet_controller` and `mission_manager`. |
| `enable_px4_control` | `false` | Start `offboard_commander`. |
| `enable_auto_arm` | `false` | Let the commander arm and enter Offboard (simulation only). |
| `min_height_m` | `1.0` | Camera height at pickup. Set to where the magnet touches the object. |
| `drop_height_m` | `1.0` | Height at which the object is released. |
| `use_magnet_feedback` | `false` | Require the IR "attached" signal after pickup and while carrying. |
| `sim_report_attached` | `false` | Simulation: fake the IR signal from the magnet state. |
| `use_px4_actuator` | `false` | Hardware: drive the relay from a Cube AUX output. |

Other tunables (alignment tolerance, retry count, timeouts) are ROS parameters of `approach_node` and `mission_manager`.

## Hardware notes

- **Magnet:** D4184 MOSFET relay module driven by a PWM output from the flight controller. In PX4, set the chosen AUX output function to *Offboard Actuator Set N* and match `actuator_index` in `magnet_controller`.
- **Attach sensor:** an IR sensor publishing `std_msgs/Bool` on `/magnet/attached`, used when `use_magnet_feedback` is enabled.
- **Camera:** ZED 2i; fill in `drone_control/hardware_config.py` (topics, intrinsics, mounting offsets) and select it with `DRONE_ENV=hardware`.
- Bench-test the magnet output with propellers removed before any flight.

## Repository layout

```
drone_ws/
├── src/drone_control/
│   ├── drone_control/          # ROS 2 nodes and config modules
│   ├── launch/                 # simulation.launch.py
│   ├── package.xml
│   └── setup.py
├── tools/                      # make_world.py and ArUco marker PNGs
├── README.md
└── .gitignore
```

## License

MIT