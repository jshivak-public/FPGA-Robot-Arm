# Actual verification results

The final RTL sources were compiled and run with Verilator 5.054 (Linux).
The standalone C++ protocol helper was built and tested with g++ C++17.
The HDL design-only lint completed successfully (no standard lint warnings).
Six self-checking testbenches finished normally, without assertion failures.

| Test | Observed result |
|---|---|
| tb_ik | PASS: 236 positive-elbow geometry vectors, with 0.125° angle tolerance |
| tb_motion | PASS: 150° numerical range, synchronized incremental motion, position conversion, reversal and retarget |
| tb_servo_bus | PASS: twelve decoded write/read wire packets, good readback, corrupt checksum rejection and missing response timeout |
| tb_robot_arm_top | PASS: serial host commands and status, full IK-motion chain, invalid targets/checksum rejection and servo I/O disabled by default |
| tb_integration | PASS: four idealized simulated servos, read-only startup, host command to simulated movement/readback, communication fault latch |
| tb_host_uart | PASS: actual 100 MHz/115200 ratio, signed host coordinates and truncated-frame timeout/recovery |
| host protocol test | PASS: C++ signed command encoding and checksum, status validation and malformed status rejection |

See `verification_logs/*.result.log` for the actual local tool outputs.
`verification_logs/lint.log` contains the final design lint output.
The HDL tests use idealized digital waveforms and simulated servo position
responses; they do NOT measure real servo behavior or mechanical positioning.
The Python floating-point reference generates expected IK vectors and is
not embedded into the RTL.

Not executed: Vivado XSIM, Vivado FPGA synthesis/implementation/place and
route, FPGA hardware, real servo tests, ROS node build/execution, physical
camera calibration or pick-and-place. XSIM scripts and source for ROS are
included for the user's own validation. No FPGA hardware pin assignments or
power/torque emergency stop circuit were provided.

Do not represent synthetic or local simulation results as physical tests.
