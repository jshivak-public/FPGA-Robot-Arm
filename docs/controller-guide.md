# FPGA-based 3-DOF robot arm — controller development package

**Simulation-first engineering prototype.** This is an AI-assisted extension of the supplied ECE 385 robot-arm RTL, made as a separate project. It implements a real generalized IK solver, Q9.7 motion logic, host UART, addressed ST3215 TX/RX, and simulated integration. It does not certify an assembled robot or claim hardware validation.

## 1. Open in Vivado (Windows)

1. Extract the entire ZIP somewhere writable, e.g. `C:\projects\fpga-robot-arm`. Keep the folders together.
2. Open Vivado (your prior project used Vivado 2023.2).
3. Open **Tcl Console** and enter the following, changing the path to where the ZIP was extracted. Use forward slashes in Tcl:

   ```tcl
   source C:/projects/fpga-robot-arm/scripts/create_project.tcl
   ```

   If the path contains spaces use braces, e.g. `source {C:/My Files/RobotArm_Vivado/scripts/create_project.tcl}`.

4. The script generates `vivado_project/RobotArm.xpr` with the Spartan-7 Urbana part **xc7s50csga324-1**, source top `robot_arm_top`, and simulation top `tb_robot_arm_top`. Open the generated XPR on subsequent launches. The Tcl script refuses to overwrite an existing generated project.
5. Select **Flow > Run Simulation > Run Behavioral Simulation**. In the simulator Tcl Console enter `run all`. The testbench finishes after its checks.
6. To run another test, close simulation, right-click that testbench under Simulation Sources and **Set as Top**, then launch behavioral simulation again. Or, with the project open:

   ```tcl
   source C:/projects/fpga-robot-arm/scripts/run_all_xsim.tcl
   ```

   Check each transcript for the corresponding `PASS` line and no errors. A PASS in the included report reflects the Verilator run, not a previously observed XSIM run.

**Manual import alternative:** Create an RTL project with that part, add only the `rtl/*.sv` files as Design Sources, add only `sim/*.sv` as Simulation Sources, and set the tops as above. No IP cores or generated ROMs are required. Do not mix old Q8.8 source files with these Q9.7 modules.

**No XDC or programming bitstream:** the board pins, clock constraint, external transceiver, and circuit-level verification have not been supplied. Vivado synthesis, implementation, timing, and XSIM still need to be run on the user's Vivado installation. The source is designed for synthesis but the math/resource/timing results on a Spartan-7 are not yet known. Do not assign random pins or program this on hardware without a verified wrapper and commissioning.

## 2. Architecture

```text
PC/ROS 2 -> 115200 UART RX -> host_command_rx -> ik_3d
    ik_3d -> isqrt64 (shared) + cordic_atan2 (shared)
    -> joint_limits -> trajectory_planner -> servo_position_map x3
    -> servo_bus_master -> st3215_packet -> uart_tx
    <- servo_bus_master <- servo_feedback_rx <- uart_rx
PC/ROS 2 <- host_status_tx <- status code/flags
```

`robot_arm_top` integrates this pipeline. Clock is 100 MHz; tick defaults to 50 Hz (one degree per tick maximum). FPGA-side host serial is separate from 1 Mbps ST3215 bus serial. All internal angle interfaces use signed 16-bit Q9.7 (1 degree = 128, 150 degrees = 19200). Coordinates are signed integer millimeters relative to the shoulder pivot. Positive z points upward.

| File | Main functionality |
|---|---|
| `robot_arm_top.sv` | Integration, command acceptance, periodic motion/servo updates, commissioning and fault latch |
| `host_command_rx.sv`, `host_status_tx.sv` | Custom host wire protocol, checksums, frame timeout, acknowledgment |
| `ik_3d.sv` | General positive-elbow IK, workspace check, multicycle math scheduling |
| `isqrt64.sv` | 32-step restoring integer square root |
| `cordic_atan2.sv` | 18-iteration vectoring CORDIC with quadrant correction |
| `joint_limits.sv` | Base ±90°, shoulder −60°..90°, elbow 0°..150° |
| `trajectory_planner.sv` | Common tick count and DDA accumulators synchronize joint arrival without variable division |
| `servo_position_map.sv` | Q9.7 degrees to 0..4095 counts, configurable offsets/directions |
| `st3215_packet.sv` | 13-byte WRITE and 8-byte READ packets with checksum |
| `servo_bus_master.sv` | Shared half-duplex transaction scheduling, readback, timeout/error masks |
| `servo_feedback_rx.sv` | Two-byte ST-series response parser |
| `uart_tx.sv`, `uart_rx.sv` | UART FSMs; rounded baud divisor; receiver synchronization |
| `hdmi_robot_display.sv` | Preserved previous display-overlay experiment; not instantiated in this controller |

## 3. IK and DDA interview notes

Link parameters are 130/120 mm from the earlier geometry model. Confirm actual calibrated pivot-to-pivot dimensions and end-effector offset against the CAD/physical assembly. This model targets the end of the second link, not necessarily the gripper fingertips.

Let a=130, b=120, r=sqrt(x²+y²), d²=r²+z², N=d²-a²-b², M=2ab.

- Reject if d² outside [(a-b)²,(a+b)²] or r=0 (yaw is underdetermined).
- S=sqrt(M²-N²).
- Yaw = atan2(y,x).
- Elbow = atan2(S,N) (positive-elbow branch; equivalent to acos(N/M)).
- Shoulder = atan2(z,r)-atan2(bS,aM+bN).
- Square roots use an unsigned radicand with 16 added fractional bits, giving Q8 roots.
- Vectoring CORDIC shifts and adds, with a small constant arctangent table in degrees Q16; final round to Q9.7.
- Reject angle-limit violations before starting motion. No collision check, tool orientation, negative elbow branch, or calibrated workspace.

For trajectory planning, compute signed deltas from the last **commanded** positions. Number of ticks n=ceil(max(abs(delta))/128). At each tick add each full delta magnitude to a separate accumulator. Subtract n repeatedly and increment/decrement the joint's temporary Q7 setpoint for every subtraction. Save the remainder for the next tick; atomically commit all three angles at the end. The final tick lands exactly at target. This is a velocity-limited joint-space move, not acceleration/jerk-limited. With STEP_Q7=128 a tick requires at most about 130 FPGA cycles, far less than 20 ms. New targets retarget from the last committed angles. Motion ticks while an update is in progress are ignored.

The servo's internal motor loop is separate. The FPGA obtains position feedback and can latch a communication fault, but it does not close a PID loop or detect tracking accuracy/collisions.

## 4. Host wire protocol

100 MHz default FPGA clock, host UART **115200 8N1**, nearest integer divider 868. Host UART must connect through appropriate voltage-level hardware, independently of the servo bus.

Command frame (10 bytes): 
`A5 5A Xlo Xhi Ylo Yhi Zlo Zhi FLAGS CHECKSUM`.
Coordinates are signed int16 mm, little-endian. Bit 0 of FLAGS closes the gripper; other bits must be zero. CHECKSUM is bitwise complement of low eight bits of the seven payload-byte sum (exclude the two headers). Host frame timeout: 10 ms between bytes. Example (130,0,120, close=1):

```
A5 5A 82 00 00 00 78 00 01 04
```

Response frame (5 bytes): `5A A5 CODE FLAGS CHECKSUM`. Checksum is complement of code+flags.

| Code | Meaning |
|---|---|
| 0 | new target accepted |
| 1 | IK failure or geometric reach error |
| 2 | joint limit violation |
| 3 | solver busy |
| 4 | frame checksum, timeout, flags or UART framing error |
| 5 | commanded trajectory arrived (NOT measured arrival) |
| 6 | servo readback/startup fault |
| 7 | host-only transport error (not RTL response) |

Status FLAGS bit0=goal_valid, bit1=moving, bit2=servo_fault, bit3=commissioned. A status event can be dropped if the host transmitter is busy; do not assume a reliable streaming acknowledgment protocol. Serialize commands, use a timeout, and never equate code 5 to measured physical motion. There is no command sequence number, retransmit, or continuous numeric telemetry over the host UART; measured positions and valid/error masks are present as FPGA top-level outputs for waveform/ILA. Bad new IK commands leave the previous accepted goal unchanged.

## 5. Servo bus protocol and safety

Defaults: IDs 1=base, 2=shoulder, 3=elbow, 4=gripper. ST-series write frame uses instruction 03, address 2A and position/time/speed little-endian. Position=2048, speed=200, ID=1 example:
`FF FF 01 09 03 2A 00 08 00 00 C8 00 F8`.

Read two bytes from present-position register 38:
`FF FF 01 04 02 38 02 BE`.
Example valid response for position 2048:
`FF FF 01 04 00 00 08 F2`.
Length includes instruction/status, params and checksum. Checksums exclude headers.

Each cycle sends four WRITE packets (only if enabled and commissioned), then four READ packets. In read-only mode it sends just the READs. The controller owns the bus during TX and releases its external direction signal before reading. Write responses, if configured, are discarded during the default 1 ms guard time; each read expects a matching ID, length, checksum, zero device error, position ≤4095, and response within 2 ms. Any failed read in an active cycle latches the top-level fault; the last error mask is preserved. Reset is needed to clear the fault. There is no external hardware emergency stop, verified motor torque disable, physical arrival detection, collision logic, or guaranteed safety under cable/fault conditions.

**Hardware is OFF by default.** Both `ALLOW_SERVO_IO` and `ALLOW_WRITES` default to 0. Do not change them just to generate a real bitstream. The integration bench overrides them in simulation only. If later commissioning:

- Board clock/reset/serial pins and timing constraints must be reviewed and added; no XDC is included. UART is a logic-level signal, not USB or RS-232.
- Verify exact ST3215 voltage variant, correct external supply and appropriate current limits, voltage-compatible half-duplex transceiver, common reference, direction polarity, and turn-around timing; never connect a powered motor bus directly to FPGA GPIO or power a servo from an FPGA logic rail.
- Verify unique servo IDs, individual center/direction/limits, physical zero, and unloaded safe travel. The default centers are not calibrated. Gripper defaults to identical neutral values intentionally; only testbenches use distinct illustrative open/closed values.
- The top-level startup readback compares measured encoder positions with the current modeled positions before allowing writes. This is a basic mismatch check, not a safe homing procedure. A reset zeros modeled angles; physical pose may not match. With the I/O gate off the mathematical controller still moves its modeled setpoints.
- `arm_enable` is a synchronized logic permit, not a safety-rated emergency stop. Disabling it aborts communication, but a real servo may continue its previous command. Use separate verified physical power/torque stop and supervision. No real assembly tests have been performed.

## 6. Test benches

See `../VERIFICATION.md` for observed local results. All are self-checking and time-limited. Use XSIM waveform objects to inspect:

- `tb_ik`: valid, done, base/shoulder/elbow Q7, internal solver state, square root and CORDIC handshake.
- `tb_motion`: tick, update_busy, moving, done, current angles, exact end states and range.
- `tb_servo_bus`: tx, rx, direction enable, packet IDs, feedback masks.
- `tb_robot_arm_top`: the host UART input/output, accepted target, solver and planner, no physical I/O by default.
- `tb_integration`: all four simulated servo IDs, startup readback, host-to-bus writes and injected communication fault.
- `tb_host_uart`: actual production clock/baud pair, signed coordinate bytes, incomplete frame timeout.

For open-source simulation on Linux with Verilator installed: `bash scripts/run_verilator.sh`. On Vivado use the Tcl flow above. Testbench clock speeds in the accelerated serial benches differ from the actual board; the separate host UART bench exercises 100MHz/115200.

## 7. Optional ROS 2 host examples

These are **separate from Vivado**. See `../host/README.md`. The C++ byte-protocol helper is tested independently; ROS nodes are starter source and have not been built here. The optional image detector requires calibrated inputs. The waypoint demonstration is deliberately routed only to the synthetic bridge; there is no calibrated autonomous hardware deployment.

## 8. Provenance and remaining work

This work extends the user's original RTL; new code and tests are AI-assisted. Earlier uart_tx/uart_rx and the display overlay are reused from the original study archive, with changes documented. The STEP CAD and offline Python geometry model are included unchanged as references. Review the actual code and run tests yourself before claiming personal authorship or implementation/validation in an interview. Do not present this package as a completed, physically tested robot.

Remaining: XSIM and Vivado synthesis/timing verification, FPGA board constraints and real electrical integration, measured mechanical offsets/limits, verified current/power budget, hardware stop behavior, physical servo bring-up, camera calibration/pose transforms, ROS build/real serial test, actual assembled pick-and-place, measured position-based supervision, and motion profiles/collision avoidance.
