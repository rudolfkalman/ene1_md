#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
./BuildOpenLoopCan.sh
ELF=build/Debug/ene1_open_loop_can.elf
openocd -f interface/stlink.cfg -f target/stm32g4x.cfg \
  -c "adapter speed ${SWD_KHZ:-1000}" \
  -c "program $ELF verify reset exit"
