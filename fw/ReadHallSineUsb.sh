#!/usr/bin/env bash
set -euo pipefail

port=${1:-/dev/ttyACM0}
if [[ ! -c "$port" ]]; then
  echo "USB CDC port not found: $port" >&2
  exit 1
fi

cd "$(dirname "$0")"
mkdir -p logs
logfile=${2:-"logs/hall_sine_$(date +%Y%m%d_%H%M%S).csv"}
echo "Reading $port; saving to $logfile" >&2
cat "$port" | tee "$logfile"
