#!/bin/bash
# Keep the original timer and recovery policy. Any uncertainty -> original probe.
if [[ ! -e "$HOME/vins_build/.watchdog_suspended" && ${FORCE_FAIL:-0} == 0 ]] && python3 -B "$HOME/faster_tracker/phase5/5a2e/health_check.py"; then
  echo '5A-2E: VINS launcher + node + IMU + odometry OK'
  exit 0
fi
exec "$HOME/vins_build/vins_watchdog.sh"
