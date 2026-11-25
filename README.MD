# Autonomous colour-object pickup and delivery (simulation)

Vision-based quadrotor pickup in PX4 SITL + Gazebo Harmonic + ROS 2 Humble.

## Versions used
- Ubuntu 22.04, ROS 2 Humble
- Gazebo Harmonic (`gz sim` 8.15.0), `ros-humble-ros-gzharmonic`
- PX4-Autopilot `main`, `v1.18.0-beta1-1296-g15c16dd3ba`
- Micro XRCE-DDS Agent [version or commit]

## Setup
1. Install PX4 (`Tools/setup/ubuntu.sh`) and build SITL: `make px4_sitl gz_x500_mono_cam_down`
2. Install the Micro XRCE-DDS Agent.
3. Create the workspace and clone `px4_msgs` (`main`) into `src/`, then copy PX4's own
   message definitions over it so both sides match:
   ```
   cd src/px4_msgs && rm -f msg/*.msg srv/*.srv
   find ~/PX4-Autopilot/msg -name '*.msg' -exec cp {} msg/ \;
   find ~/PX4-Autopilot/srv -name '*.srv' -exec cp {} srv/ \;
   ```
4. `pip3 install --user "numpy<2"` (OpenCV from ROS needs numpy 1.x)
5. `colcon build --symlink-install` and `source install/setup.bash`
6. Generate the world: `python3 tools/make_world.py`

## Run (in this order)
1. `MicroXRCEAgent udp4 -p 8888`
2. `PX4_GZ_WORLD=pickup make px4_sitl gz_x500_mono_cam_down` (in the PX4 folder)
3. Camera bridge (`ros_gz_bridge`, `/world/pickup/...` topics remapped to `/camera/...`)
4. `ros2 run drone_control offboard_commander`
5. `ros2 run drone_control color_detector --ros-args -p target_color:=red`
6. `ros2 run drone_control target_localizer`
7. `ros2 run drone_control approach_node`

## Status
- [x] Colour detection, depth, world position, autonomous approach
- [ ] Simulated electromagnet, pickup, carry, release
- [ ] Search state, trials, wind and noise