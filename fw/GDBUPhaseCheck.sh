#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
ELF="build/Debug/ene1_u_phase_pwm_check.elf"
if [[ ! -f "$ELF" ]]; then
  echo "Missing $ELF; run ./Build.sh first." >&2
  exit 1
fi
arm-none-eabi-gdb -nx "$ELF" \
  -ex "target extended-remote localhost:3333" \
  -ex "monitor reset halt" \
  -ex "load" \
  -ex "monitor reset halt" \
  -ex "break UPhasePwm_SpiCheckComplete" \
  -ex "continue" \
  "$@"
