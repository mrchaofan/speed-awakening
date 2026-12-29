#!/bin/bash
# 从 UE 工程直接启动原版城市，默认漫游。按 N 切换昼夜。
set -e
cd "$(dirname "$0")"
exec SpeedAwakening/Scripts/ue.sh play "-SAMode=${1:-roam}"
