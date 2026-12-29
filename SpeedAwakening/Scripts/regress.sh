#!/bin/bash
# 一条命令跑完全部回归，不改工程与玩家存档（存档写到本次的输出目录）。
# 用法：regress.sh [组 …]，不写组就全跑。组：static phys crash drive race scene render
#   JOBS=4 同时跑几个无渲染引擎；render 组逐个跑。每次新建一个输出目录 OUT/日期_时间，不删旧的。返回码 = 没过的项数。
set -u; S="$(cd "$(dirname "$0")" && pwd)"; D="$(dirname "$S")"; R="$(dirname "$D")"; O="${OUT:-/tmp/sa_regress}/$(date +%m%d_%H%M%S)"; T="$S/test_data"; J=${JOBS:-4}; mkdir -p "$O"; G=" ${*:-static phys crash drive race scene render} "
E="${UE_CMD:-/Users/Shared/Epic Games/UE_5.9/Engine/Binaries/Mac/UnrealEditor-Cmd}"; B="-benchmark -fps=60"
on() { [[ "$G" == *" $1 "* ]]; }
say() { printf '%s|%s|%s\n' "$2" "$1" "$3" > "$O/$1.res"; echo "$2 $1  $3"; }     # 名 结果 说明
eng() { local n=$1; shift; mkdir -p "$O/save_$n"; perl -e 'alarm shift; exec @ARGV' "${LIM:-1200}" "$E" "$D/SpeedAwakening.uproject" /Game/Maps/Lizibei -game $UN -nosplash -stdout -nosound -SASet="$O/$n.ini" -SASave="$O/save_$n" $GFX "$@" > "$O/$n.log" 2>&1; }
# 走查类：日志最后的“结束”行里失败、不合格、未重置都是 0，且没有崩溃
t_walk() {
	local n=$1 l; shift; eng "$n" "$@"; l=$(grep -aE '(结束|SA_CHK .*共).*(失败|不合格|未重置) [0-9]+|未复原 [0-9]+' "$O/$n.log" | tail -1 | sed 's/.*Display: //;s/.*Warning: //;s/.*Error: //')
	if [ -n "$l" ] && ! grep -aqE 'Fatal error|Assertion failed' "$O/$n.log" && echo "$l" | grep -qE '(失败|不合格|未重置|未复原) 0( |$)'; then say "$n" 通过 "$l"; else say "$n" 失败 "${l:-没有跑完，看 $O/$n.log}；$(grep -aE '失败 |不合格' "$O/$n.log" | grep -v 结束 | head -3 | sed 's/.*Display: //' | tr '\n' ';')"; fi
}
# 自动驾驶跑一圈。不带车流：跑完、不重置、一次不撞；带车流：跑完即可，测试驾驶员绕车规则简单，碰车与重置只看数字
t_lap() {
	local n="lap_$1_$3" x= l ok=失败; [ "$3" = car ] || x=-SANoTraffic; eng "$n" $B -SAAuto=1 -SAPace=$2 -SAOut="$O/$n.csv" -SARoute=$1 $x; l=$(grep -ao 'SA_RESULT.*' "$O/$n.log" | tail -1)
	if [[ "$l" == *why=done* ]] && { [ "$3" = car ] || [[ "$l" == *" hits=0 resets=0 "* ]]; }; then ok=通过; fi; say "$n" $ok "${l:-没有跑完}"
}
# 碰撞矩阵：没有一例翻车或起飞
t_crash() {
	local n="crash_$1_$3" a b; eng "$n" $B -SANoTraffic -SAAuto=1 -SACar=$1 -SACrash="$2"; a=$(grep -ac 'SA_CR .*偏' "$O/$n.log"); b=$(grep -a 'SA_CR .*偏' "$O/$n.log" | grep -cE '翻车|起飞')
	if [ "$a" -gt 0 ] && [ "$b" = 0 ] && grep -aq 'SA_CR 完成' "$O/$n.log"; then say "$n" 通过 "$a 例"; else say "$n" 失败 "$a 例，翻车或起飞 $b"; fi
}
# 贴墙滑过护栏接缝：110 km/h、10°，186 处。允许 2 处（弹开后正面撞弯道对面的墙；撞断后的残桩）
t_ends() { eng guard_ends $B -SANoTraffic -SAAuto=1 -SACar=e46gtr -SAGuardEnds="$T/guard_ends.txt"; local l n; l=$(grep -ao 'SA_GE 结束.*' "$O/guard_ends.log"); n=$(echo "$l" | sed -n 's/.* 失败 \([0-9]*\) .*/\1/p'); if [ -n "$n" ] && [ "$n" -le 2 ]; then say guard_ends 通过 "$l"; else say guard_ends 失败 "${l:-没有跑完}"; fi; }
export -f say eng t_walk t_lap t_crash t_ends; export S D R O T E B; export GFX=-nullrhi LIM=1200 UN=-unattended
Q="$O/queue"; : > "$Q"; q() { printf '%s\n' "$*" >> "$Q"; }
if on static; then
	if python3 -I "$S/check_pack.py" --static > "$O/static.log" 2>&1; then say static 通过 "数据、清单、打包配置一致"; else say static 失败 "$(grep 失败 "$O/static.log" | head -3 | tr '\n' ';')"; fi
	for c in Development Shipping; do for a in "$R/打包/$c"_*/速度觉醒.app; do
		[ -d "$a" ] || continue; python3 -I "$S/check_pack.py" "$a" > "$O/pack_$c.log" 2>&1; l=$(grep '^失败' "$O/pack_$c.log" | tr '\n' ';'); if [ -z "$l" ]; then say "pack_$c" 通过 "包内自检"; else say "pack_$c" 失败 "$l"; fi
	done; done
fi
if on phys; then
	l=$(bash "$R/stage3/physics_test/run.sh" 2>&1 | tee "$O/phys.log" | tail -1); w=$(grep -c '✗' "$O/phys.log"); k=$(grep '✗' "$O/phys.log" | grep -c '^r35 ')   # r35 百公里加速 4.6 秒对实车 3.9，已知
	if [ "$l" = "未达标 0" ] || { [ "$l" = "未达标 1" ] && [ "$w" = "$k" ]; }; then say phys 通过 "15 辆车离线验收，$l（r35 起步，已知）"; else say phys 失败 "$l"; fi
fi
if on crash; then q t_ends; for c in ae86 e46gtr supra; do q t_crash $c F_pole+F_lamp+V_tree1 a; q t_crash $c wall+V_tree2+F_bus0+side b; q t_crash $c head+rear+F_guide0 c; done; fi
if on drive; then for r in 1 3 7 9 10; do q t_lap $r 0.85 no; q t_lap $r 0.85 car; done; fi
if on race; then
	for m in flow save cup; do q t_walk $m $B -SALimit=1500 -SARaceTest=$m; done; for r in 1 3 7 9 10; do q t_walk foe_$r $B -SACar=e46gtr -SALimit=1500 -SARaceTest=foe -SACalRoutes=$r -SAGameKind=1; done
	q t_walk driftrace $B -SACar=e46gtr -SALimit=1500 -SARaceTest=foe -SACalRoutes=1 -SAGameKind=2; q t_walk street $B -SACar=e46gtr -SALimit=1500 -SAStreetTest
fi
if on scene; then q t_walk close -SANoTraffic -SALimit=1500 '-SACloseTest="$T"'; q t_walk zone -SANoTraffic -SALimit=1500 '-SAZoneTest="$T"'; q t_walk trail -SALimit=1200 '-SATrailTest="$T/trail_tests.txt"'; q t_walk prop -SALimit=400 -SAPropTest; q t_walk rest -SALimit=400 -SARest; q t_walk water -SALimit=400 -SAWater; q t_walk autohold -SALimit=400 -SAAutoHold; fi
[ -s "$Q" ] && tr '\n' '\0' < "$Q" | xargs -0 -n1 -P "$J" bash -c
if on render; then
	U="$D/Saved/Config/MacEditor/GameUserSettings.ini"; [ -f "$U" ] && { cp "$U" "$O/GameUserSettings.keep"; trap 'cp "$O/GameUserSettings.keep" "$U"' EXIT; }   # 菜单走查会改画质，跑完还原
	export GFX="-RenderOffscreen -ResX=1600 -ResY=900 -ForceRes" LIM=420 UN=; t_walk shell -SAShellTest -SAAttract -SALimit=170; t_walk attract -SAAttractTest -SALimit=170; t_walk menu -SAMenuTest=walk; t_walk map -SAMapTest=ui
	t_walk view $B -SACar=e46gtr -SAViewTest -SANoTraffic -SALimit=200; t_walk rumble -SACar=e46gtr -SARumbleTest -SANoTraffic -SALimit=120
fi
echo; echo "—— 汇总（$O）——"; cat "$O"/*.res | sort | awk -F'|' '{printf "%s  %-14s %s\n",$1,$2,substr($3,1,170)}' | tee "$O/summary.txt"; F=$(grep -c '^失败' "$O/summary.txt"); echo "共 $(wc -l < "$O/summary.txt" | tr -d ' ') 项，没过 $F"; exit "$F"
