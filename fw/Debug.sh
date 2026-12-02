#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
openocd -f interface/stlink.cfg -f target/stm32g4x.cfg \
  -c "adapter speed ${SWD_KHZ:-1000}"
