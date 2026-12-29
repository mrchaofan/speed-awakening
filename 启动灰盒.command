#!/bin/bash
# 双击运行灰盒试驾（窗口模式）。退出：Cmd+Q
cd "$(dirname "$0")" && MAP=/Game/Maps/Greybox SpeedAwakening/Scripts/ue.sh play > /tmp/speed_awakening_play.log 2>&1
