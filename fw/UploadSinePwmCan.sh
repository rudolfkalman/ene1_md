#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
./BuildSinePwmCan.sh
ELF=build/Debug/ene1_sine_pwm_can.elf
openocd -f interface/stlink.cfg -f target/stm32g4x.cfg \
  -c "adapter speed ${SWD_KHZ:-1000}" \
  -c "program $ELF verify reset exit"
