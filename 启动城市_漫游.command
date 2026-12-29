#!/bin/bash
# 双击运行李子坝城市（漫游模式：车周围 260 米全细节，随车移动）。N 键切换 白天/黄昏/夜晚；退出：Cmd+Q。优先用独立包（占内存少），没有包时用编辑器版
cd "$(dirname "$0")"; A=$(ls -td 打包/Shipping_*/速度觉醒.app 2>/dev/null | head -1)   # 先用最近打好的正式包
if [ -n "$A" ] && [ -d "$A/Contents/UE" ]; then open -n -a "$PWD/$A" --args -windowed -ResX=1600 -ResY=900 -SAMode=roam; else SpeedAwakening/Scripts/ue.sh play -SAMode=roam > /tmp/speed_awakening_play.log 2>&1; fi
