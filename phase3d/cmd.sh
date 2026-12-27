#!/bin/bash
set -eu
case ${1:-} in
 r|n|s|a|c) docker exec faster_tracker_3d python3 -c 'import sys,socket;socket.socket(socket.AF_UNIX,socket.SOCK_DGRAM).sendto(sys.argv[1].encode(),"/tmp/ground.cmd")' "$1"; sleep .2;;
 i) ;;
 *) echo 'r 当前位置识别 | n 普通 | a 重新授权 | s 扫描 | c 取消 | i 状态';exit 2;;
esac
docker logs --tail 6 faster_tracker_3d
