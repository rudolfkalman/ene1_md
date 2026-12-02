#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
ELF=build/Debug/ene1_open_loop_can.elf
if [[ ! -f "$ELF" ]]; then
  echo "Missing $ELF; run ./BuildOpenLoopCan.sh first." >&2
  exit 1
fi
arm-none-eabi-gdb -nx "$ELF" \
  -ex 'target extended-remote localhost:3333' \
  -ex 'monitor halt' \
  -ex 'p/x $pc' \
  -ex 'p/x *(unsigned int *)0x40022020' \
  -ex 'x/2wx 0x08000000' \
  -ex 'if $pc >= 0x08000000 && $pc < 0x08020000' \
  -ex 'p/s open_loop_diag' \
  -ex 'p/x u_phase_diag' \
  -ex 'else' \
  -ex 'printf "MCU is outside application Flash; diagnostics RAM is not valid. Check BOOT options/PB8.\\n"' \
  -ex 'end' \
  "$@"
