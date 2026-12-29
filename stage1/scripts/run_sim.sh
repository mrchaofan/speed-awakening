#!/bin/bash
# 编译（可选 -b）并无画面实跑：run_sim.sh [-b] 圈数 配速 标签
cd "$(dirname "$0")/../.."; U=SpeedAwakening/Scripts/ue.sh
if [ "$1" = -b ]; then shift; $U build > /tmp/build.log 2>&1; grep -q 'Result: Succeeded' /tmp/build.log || { grep -E 'error:|Error' /tmp/build.log | head -20; exit 1; }; echo "编译通过"; fi
SECONDS=0; O="$PWD/stage1/data/sim_$3.csv"; rm -f "$O"; T=$3; $U sim $1 $2 "$O" "${@:4}" > /tmp/sim_$T.log 2>&1; echo "实跑用时 ${SECONDS}s"
grep -E 'SA_|Fatal error|Assertion' -A2 /tmp/sim_$T.log | grep -vE '^--|^\s*$' | sed 's/.*LogTemp: //' | cut -c1-260 | head -30
