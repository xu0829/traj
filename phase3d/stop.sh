#!/bin/bash
set -eu
docker stop -t 5 faster_tracker_3d
docker rm faster_tracker_3d
