#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
ELF=build/Debug/ene1_hall_sine_usb.elf
if [[ ! -f "$ELF" ]]; then
  echo "Missing $ELF; run ./BuildHallSineCan.sh first." >&2
  exit 1
fi
arm-none-eabi-gdb -nx "$ELF" \
  -ex 'set pagination off' \
  -ex 'target extended-remote localhost:3333' \
  -ex 'monitor reset halt' \
  -ex load \
  -ex 'monitor reset halt' \
  -ex 'break HallSine_ReadyToRun' \
  -ex continue "$@"
