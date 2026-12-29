#!/bin/bash
# 重新标定赛事目标时间：引擎内测试驾驶员实跑（无渲染）→ race_runs.txt → race.txt。改了车辆参数、路面或路线后跑一次
# 用法 race_cal.sh [车,车] [配速,配速] [路线,路线]。每条路线一个进程；同一“车 路线 配速”覆盖旧结果，其余保留，所以可以分几次跑。KEEP=0 先清空旧结果
D=$(cd "$(dirname "$0")/.." && pwd); E="/Users/Shared/Epic Games/UE_5.9/Engine/Binaries/Mac/UnrealEditor-Cmd"; T=$(mktemp -d); F="$D/Scripts/race_runs.txt"; [ "$KEEP" = 0 ] && rm -f "$F"
for r in $(echo ${3:-1,3,7,9,10} | tr , ' '); do
	until [ $(ps -axo comm= | grep -cE 'MacOS/UnrealEditor$|Mac/UnrealEditor-Cmd$') -lt ${MAXE:-5} ]; do sleep 2; done   # 机器上已有 5 个引擎就等
	"$E" "$D/SpeedAwakening.uproject" /Game/Maps/Lizibei -game -nullrhi -nosound -unattended -nosplash -stdout -benchmark -fps=60 -SARaceTest=cal -SACalCars=${1:-f40,r35,supra,e46gtr,v60,ae86,golf2,santana} -SACalPace=${2:-0.85,1.0,1.2} -SACalRoutes=$r -SASave=$T/s -SALimit=100000 > "$T/log$r" 2>&1
	grep -a 'SA_CAL ' "$T/log$r" | sed 's/.*SA_CAL //' > "$T/new"; echo "路线 $r 实跑 $(wc -l < "$T/new") 局，日志 $T/log$r"
	{ echo "# 车 路线 配速 用时 第一段 前两段 漏检查点 重置；测试驾驶员实跑，用时 0 = 没跑完"; cat "$T/new" "$F" 2>/dev/null | grep -v '#' | awk '!q[$1" "$2" "$3]++' | sort -k2n -k1,1 -k3n; } > "$T/all"; cp "$T/all" "$F"
done
python3 "$D/Scripts/race_targets.py"
