#!/bin/bash
# On a clean, disarmed bench only. Never touch an existing session.
set -eu
cd "$(dirname "$0")"
if docker ps -a --format '{{.Names}}' | grep -Eq '^faster_tracker_(4b_odom|4b_target|4b_view|4b_plan|tag|2a|2b|3d)$'; then exit 2; fi
run(){ bash onekey_4b.sh "$@"; }
ids(){ docker ps -q --filter label=xu.phase4=shadow | sort; }
run start
trap 'run stop' EXIT
before=$(ids); test "$(wc -l <<<"$before")" = 8
run start
test "$before" = "$(ids)"
run status
run stop
trap - EXIT
run stop
test -z "$(ids)"
