#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
./BuildHallCal.sh
openocd -f interface/stlink.cfg -f target/stm32g4x.cfg \
  -c "adapter speed ${SWD_KHZ:-1000}" \
  -c "program build/Debug/ene1_hall_cal.elf verify reset exit"
