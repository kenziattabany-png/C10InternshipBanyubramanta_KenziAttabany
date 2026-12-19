#!/usr/bin/env bash
set -e
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd ~/ardupilot/ArduSub
exec ~/ardupilot/Tools/autotest/sim_vehicle.py \
  -v ArduSub \
  --model JSON \
  --add-param-file="$SCRIPT_DIR/src/banyu_description/config/ardusub_waduh.parm" \
  --out=udp:127.0.0.1:14550 \
  --out=udp:127.0.0.1:14551 \
  --console
