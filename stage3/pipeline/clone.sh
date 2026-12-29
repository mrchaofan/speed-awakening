#!/bin/bash
# 建隔离工作区：clone.sh 目标目录。APFS 写时复制，瞬间完成、几乎不占空间
set -eu; R="$(cd "$(dirname "$0")/../.." && pwd)"; W=$1; [ -e "$W" ] && { echo "已存在 $W"; exit 1; }
mkdir -p "$W/stage2" "$W/stage3" "$W/SpeedAwakening/Content"; ln -s "$R/.venv" "$W/.venv"
cp -Rc "$R/stage0" "$R/stage1" "$W/"; for d in scripts data tex people; do cp -Rc "$R/stage2/$d" "$W/stage2/"; done; for d in scripts data build; do cp -Rc "$R/stage3/$d" "$W/stage3/"; done; cp -Rc "$R/SpeedAwakening/Content/Data" "$W/SpeedAwakening/Content/"
