#!/bin/bash
set -eu
cd "$(dirname "$0")"
for entry in 'monitor.conf vins-watchdog.service.d/50-phase5.conf' 'no-pos-record.conf vins-onekey.service.d/50-phase5.conf' 'phase5-health.service phase5-health.service'; do
  read -r src dest <<< "$entry"
  if [[ -e /etc/systemd/system/$dest ]]; then cmp "$src" "/etc/systemd/system/$dest"; fi
done
sudo rm -f /etc/systemd/system/{vins-watchdog,vins-onekey}.service.d/50-phase5.conf
sudo systemctl daemon-reload
sudo systemctl disable --now phase5-health.service
sudo rm -f /etc/systemd/system/phase5-health.service
sudo systemctl daemon-reload
