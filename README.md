# FPGA Robotic Arm Controller

A simulation-first 3-DOF robotic arm controller combining SystemVerilog motion-control logic, C++ ROS 2 host nodes, and a mechanical CAD model. The target platform is the Xilinx Spartan-7 Urbana (xc7s50csga324-1).

**Project status:** RTL simulation prototype. Physical assembly, FPGA implementation and ROS 2 runtime validation remain outstanding. The controller is an AI-assisted extension of earlier ECE 385 study RTL; see the [controller guide](docs/controller-guide.md) for provenance and limitations.

<p align="center"><img src="https://raw.githubusercontent.com/jshivak-public/james-shivak-portfolio/main/public/projects/robotic-arm/fusion.webp" alt="Fusion 360 CAD model of the proposed three-axis robotic arm" width="650"></p>

*Mechanical CAD model; the physical arm is not yet assembled.*

[Engineering portfolio](https://james-shivak-portfolio.vercel.app) · [Verification results](VERIFICATION.md) · [ROS 2 host guide](host/README.md)

## Engineering highlights

| Control function | Implementation |
|---|---|
| Inverse kinematics | Q9.7 fixed-point angles, CORDIC atan2, integer square root |
| Motion planning | Joint limits and synchronized digital differential analyzer (DDA) steps |
| Servo communication | ST3215 protocol, 1 Mbps half-duplex UART and status readback |
| Host integration | C++ ROS 2 bridge, OpenCV target candidates and explicit motion selection |
| Verification | 236 IK vectors, six passing RTL benches and a standalone C++ protocol test (archived results) |

## Architecture

```mermaid
flowchart TD
    A[Camera image] --> B[ROS 2 vision candidate]
    B --> C[Explicit target selection]
    C --> D[C++ serial bridge]
    W[Dry-run waypoint demo] --> E[Synthetic bridge mode only]
    D -->|115200 baud UART| F[FPGA command parser]
    F --> G[Q9.7 inverse kinematics]
    G --> H[Joint limits and DDA trajectory planner]
    H --> I[Servo position mapping]
    I --> J[ST3215 bus master]
    J <-->|1 Mbps half-duplex UART| K[Servo interface]
    J --> L[Host status transmitter]
    L --> D
```

The FPGA uses a 100 MHz clock, an 18-iteration CORDIC atan2 engine, a 32-step integer square-root engine and a 50 Hz default motion tick. The trajectory planner synchronizes joint arrival in commanded joint space. Servo readback is supported but is not a closed-loop FPGA position controller.

## Repository layout

| Directory | Contents |
|---|---|
| `rtl/` | SystemVerilog controller and peripheral modules |
| `sim/` | Six self-checking RTL testbenches |
| `host/arm_bridge/` | ROS 2 C++ package, protocol header and build metadata |
| `host/tests/` | Standalone C++ protocol test |
| `reference/` | STEP CAD model and Python geometry reference |
| `scripts/` | Vivado project generation, XSIM and Verilator scripts |
| `verification_logs/` | Archived simulation and lint evidence |
| `docs/` | Detailed architecture, protocol and hardware limitations |

## ROS 2 nodes

| Node | Purpose |
|---|---|
| `bridge` | Encodes Cartesian commands, parses status, and handles serial transport; dry-run by default |
| `vision_target` | OpenCV HSV segmentation, largest contour, centroid and calibrated planar homography; publishes candidates only |
| `waypoint_demo` | Dry-run approach, grip, lift, move, release and retract sequencing |

See [ROS 2 setup and topic examples](host/README.md). With ROS 2, colcon, ament and the required dependencies installed and sourced, run from the repository root:

```bash
colcon build --base-paths host/arm_bridge --packages-select arm_bridge --cmake-args -DBUILD_VISION_NODE=ON
source install/setup.bash
ros2 run arm_bridge bridge
```

The vision build is optional; omit the CMake flag if OpenCV, sensor_msgs or cv_bridge are unavailable. No automatic camera-to-hardware motion is enabled.

## Build and test

For Vivado, run `source /absolute/path/to/fpga-robot-arm/scripts/create_project.tcl` in the Tcl console, then launch behavioral simulation. No board constraints or bitstream are supplied.

For Linux with Verilator installed:

```bash
bash scripts/run_verilator.sh
```

Standalone C++17 protocol test (no ROS dependency):

```bash
g++ -std=c++17 -Wall -Wextra -pedantic -Ihost/arm_bridge/include host/tests/test_protocol.cpp -o /tmp/arm_protocol_test
/tmp/arm_protocol_test
```

## Verification and limitations

<p align="center"><img src="https://raw.githubusercontent.com/jshivak-public/james-shivak-portfolio/main/public/projects/robotic-arm/trajectory.png" alt="Earlier motion-planning simulation waveform" width="760"></p>

*Earlier block-level motion simulation shown for illustration; see the archived verification report for tests of the current source.*

The supplied verification archive records six passing RTL benches, including 236 IK vectors, and a passing standalone C++ protocol test. See [verification results](VERIFICATION.md) and the archived logs. These are digital simulations, not measurements of physical motion. ROS nodes have not been compiled or run in the supplied environment. Hardware bring-up requires verified pin constraints, electrical interfaces, calibration and independent physical stopping provisions.

## Further reading

- [Detailed controller guide](docs/controller-guide.md)
- [ROS 2 host documentation](host/README.md)
- [Verification report](VERIFICATION.md)

No open-source license is asserted; confirm rights to publish the original and contributed materials before making the repository public.
