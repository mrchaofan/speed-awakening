#!/bin/bash
# 离线验收，逐车并行（8 进程）。run.sh [车型] [-v]；run.sh -cmp 输出实车对照与手感指标表
cd "$(dirname "$0")/../.."; T=stage3/physics_test; F=${PHYS:-SpeedAwakening/Content/Data/physics.txt}; clang++ -O2 -std=c++17 -Wshadow -o $T/physics_test $T/main.cpp SpeedAwakening/Source/SpeedAwakening/SAVehicleModel.cpp || exit 2
case "$1" in ""|-cmp) ;; *) exec $T/physics_test $F "$@";; esac
[ "$1" = -cmp ] && $T/physics_test $F none -cmp 2>/dev/null
O=$(mktemp -d); C=$(grep ' mass ' $F | cut -d' ' -f1 | sort); echo "$C" | xargs -P 8 -I{} sh -c "$T/physics_test $F {} $1 > $O/{}"; for c in $C; do grep -v '^未达标' $O/$c; done; [ "$1" = -cmp ] || echo "未达标 $(cat $O/* | grep '^未达标' | awk '{n+=$2} END {print n}')"; rm -r $O
