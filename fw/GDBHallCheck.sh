#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
ELF=build/Debug/ene1_hall_check.elf
if [[ ! -f "$ELF" ]]; then
  echo "Missing $ELF; run ./BuildHallCheck.sh first." >&2
  exit 1
fi
if ! timeout 2 bash -c 'exec 3<>/dev/tcp/127.0.0.1/3333' 2>/dev/null; then
  echo "OpenOCD is not listening on localhost:3333. Run ./Debug.sh in another terminal and leave it open." >&2
  exit 1
fi
arm-none-eabi-gdb -nx "$ELF" \
  -ex 'set pagination off' \
  -ex 'target extended-remote localhost:3333' \
  -ex 'monitor reset halt' \
  -ex load \
  -ex 'monitor reset halt' \
  -ex 'break Hall_ReadyToObserve' \
  -ex continue "$@"
