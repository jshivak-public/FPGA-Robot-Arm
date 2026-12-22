#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
mkdir -p build
for tb in tb_ik tb_motion tb_servo_bus tb_robot_arm_top tb_integration tb_host_uart; do
  verilator --binary --timing -Wno-fatal -j 2 --Mdir "$PWD/build/$tb" --top-module "$tb" rtl/*.sv "sim/$tb.sv"
  "build/$tb/V$tb"
done
