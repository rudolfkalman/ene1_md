#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
ELF="build/Debug/ene1_u_phase_timer_only.elf"
if [[ ! -f "$ELF" ]]; then
  echo "Missing $ELF; run ./Build.sh first." >&2
  exit 1
fi
openocd -f interface/stlink.cfg -f target/stm32g4x.cfg \
  -c "adapter speed ${SWD_KHZ:-1000}" \
  -c "program $ELF verify reset exit"
