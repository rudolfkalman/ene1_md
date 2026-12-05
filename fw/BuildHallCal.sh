#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
cmake --preset Debug
cmake --build build/Debug --target ene1_hall_cal.elf
