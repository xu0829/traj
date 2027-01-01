#!/usr/bin/env bash
set -euo pipefail
base=$HOME/faster_tracker
cd "$(dirname "$0")"
sha256sum --quiet -c SHA256SUMS
src=$PWD
(cd "$base/phase4" && sha256sum --quiet -c "$src/phase4.sha256")
dest=$base/phase5/5a2d
if [[ -e $dest || -L $dest ]]; then echo '5a2d 已存在，未覆盖'; exit 1; fi
stage=$(mktemp -d "$base/phase5/.install5a2d.XXXXXX")
cp -- *.py *.sh phase4.sha256 SHA256SUMS "$stage/"
(cd "$stage" && sha256sum --quiet -c SHA256SUMS && bash -n onekey_5a2d.sh && bash -n record90.sh)
mv -Tn "$stage" "$dest"
[[ ! -d $stage ]]
echo "已安装 $dest；未启动任何节点。"
bash "$dest/onekey_5a2d.sh" replay
