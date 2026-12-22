# Optional ROS 2 host development source (Linux)

This package is independent of Vivado. It provides C++ starter nodes for a ROS
2 system and a standalone format unit test. The ROS nodes were not compiled
or run in the build environment. They are AI-assisted development source.

## Standalone protocol test (no ROS dependency)
From this host directory:
```sh
g++ -std=c++17 -Wall -Wextra -pedantic -Iarm_bridge/include tests/test_protocol.cpp -o test_protocol
./test_protocol
```

## ROS 2 build
With an installed/sourced ROS 2 environment, C++17, colcon and ament:
```sh
mkdir -p ~/arm_ws/src
cp -r arm_bridge ~/arm_ws/src/
cd ~/arm_ws
colcon build --packages-select arm_bridge
source install/setup.bash
ros2 run arm_bridge bridge
```

The bridge defaults to **dry_run=true**: status code 0/5 is synthetic, tagged
source=1; it does not perform IK, move hardware or validate reachability.

Manual command (signed integer millimeters, close=0/1):
```sh
ros2 topic pub --once /arm/command std_msgs/msg/Int32MultiArray "{data: [130, 0, 120, 0]}"
ros2 topic echo /arm/status
```

In a second terminal with ROS sourced:
```sh
ros2 run arm_bridge waypoint_demo
ros2 topic pub --once /arm/demo_pick_place std_msgs/msg/Int32MultiArray "{data: [130, 0, 120, 120, 40, 100]}"
```
The waypoint demo sends approach, grip, lift, move, release and retract commands
to the separate **/arm/demo_command** topic, which the bridge subscribes to ONLY
in dry-run mode. It advances on synthetic status. It is not a physical controller.
Manual input topic /arm/manual is forwarded to /arm/command only when demo inactive.
Don't run other command publishers while a demo is active.

Real serial use requires the FPGA host UART and verified level-compatible adapter.
Only after verifying the bench setup, use the bridge option
`--ros-args -p dry_run:=false -p port:=/dev/ttyUSB0`.
The real bridge serializes acknowledgments and reports timeouts; code 5 is a
commanded-setpoint event, not measured arrival. It never sends servo UART packets
directly. FPGA hardware servo I/O is disabled by default independently of the bridge.

## Optional vision candidate node
The `vision_target.cpp` node uses a simple green HSV threshold, finds the
largest region, and converts its centroid to robot-plane millimeters using a
supplied calibrated 3x3 homography. This is color blob detection, not a trained
object detector. This is deliberately NOT an automatic motion source: it only
publishes `/arm/vision_candidate` [x_mm,y_mm,z_mm].

Install the ROS sensor_msgs and cv_bridge packages and OpenCV for your ROS
distribution; then use:
```sh
colcon build --packages-select arm_bridge --cmake-args -DBUILD_VISION_NODE=ON
source install/setup.bash
ros2 run arm_bridge vision_target
```
Without nine calibrated homography coefficients it publishes no candidates.
Supply the actual pixel-to-robot-mm coefficients as a ROS double-array parameter
`homography_mm` and calibrated plane height `plane_z_mm`. Fixed planar
homography requires a fixed known camera pose; the forearm-mounted camera
needs updated pose transformations if the arm moves. Never use identity or
made-up calibration to command physical motion. A user or task planner must
explicitly select the candidate and provide a place coordinate, then validate
a collision-free trajectory. The dry-run waypoint node is not that safety system.
