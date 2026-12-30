#!/bin/bash
# 独立包走查。用法：walk_pack.sh 速度觉醒.app [-quick] [-only=菜单,地图]
#   -quick 不跑赛事全流程；-only 只跑名字里含所列字样的项。
#   Development 包：逐项自动走查（片头、菜单、画质、地图、换车、赛事、跑圈、缺文件、存档位置、退出），看日志里的“结束 失败 N”。
#   Shipping 包：测试参数已失效，只能查启动、参数清除、存档位置、缺文件时自行退出、包未被改写；其余按末尾清单人工过一遍。
#   全程离屏运行，存档写到临时目录（-UserDir），不碰玩家存档。同一时刻只开一个进程；内存约 10 GB，别和引擎烘焙同时跑。
set -u; A="${1:?给出 .app 路径}"; shift; Q=; ONLY=; for a in "$@"; do case "$a" in -quick) Q=1 ;; -only=*) ONLY="${a#-only=}" ;; *) echo "不认识的参数 $a"; exit 2 ;; esac; done; A="$(cd "$A" && pwd)"; X=$(/usr/libexec/PlistBuddy -c "Print CFBundleExecutable" "$A/Contents/Info.plist"); B="$A/Contents/MacOS/$X"
case "$X" in *Shipping*) C=Shipping ;; *) C=Development ;; esac
W=$(mktemp -d /tmp/sa_walk.XXXXXX); bad=0; PID=; trap '[ -n "$PID" ] && kill $PID 2>/dev/null' EXIT INT TERM; touch "$W/start"; echo "SA_WALK $C 日志与临时存档 $W"
ck() { if [ "$1" = 0 ]; then echo "通过 $2"; else echo "失败 $2"; bad=$((bad+1)); fi; }
on() { [ -z "$ONLY" ] && return 0; local k; for k in ${ONLY//,/ }; do case "$1" in *$k*) return 0 ;; esac; done; return 1; }
base=(-ResX=1600 -ResY=900 -ForceRes -windowed -nosplash -nosound)
# go 名 最长秒数 参数...：跑到自己退出，超时就停掉；返回码放 RC（124 = 超时）
go() { local n=$1 t=$2; shift 2; mkdir -p "$W/$n"; "$B" "${base[@]}" -stdout -FullStdOutLogOutput "-UserDir=$W/$n/" "$@" > "$W/$n.log" 2>&1 & PID=$!; local i=0; while kill -0 $PID 2>/dev/null && [ $i -lt $t ]; do sleep 1; i=$((i+1)); done; if kill -0 $PID 2>/dev/null; then kill $PID; wait $PID 2>/dev/null; RC=124; else wait $PID; RC=$?; fi; PID=; }
# auto 名 最长秒数 结束行前缀 参数...：看走查自己的统计
auto() { local n=$1 t=$2 k=$3; shift 3; RC=-1; on "$n" || return 0; go "$n" "$t" -RenderOffscreen "$@"; local l=$(grep -aoE "$k.*结束.*" "$W/$n.log" | tail -1); if [ -n "$l" ] && ! grep -aqE "$k 失败|Fatal error|Assertion failed" "$W/$n.log" && echo "$l" | grep -qE '失败 ?0'; then ck 0 "$n：$l"; else ck 1 "$n：${l:-没跑到结束}（返回码 $RC）"; grep -aoE "$k 失败.*|Fatal error.*|Assertion failed.*" "$W/$n.log" | head -5 | sed 's/^/    /'; fi; }
if [ $C = Development ]; then
	auto 外壳与片头切换 200 SA_SHELL_T -SAShellTest -SAAttract
	if on 外壳与片头切换; then grep -aq "SA_SHELL 数据核对.*问题 0" "$W/外壳与片头切换.log"; ck $? "数据齐全"
	L=$(grep -aE 'LogStreaming: (Warning|Error)|Failed to load|Failed to find object|读取失败' "$W/外壳与片头切换.log" | grep -av "/Game/City/Meshes/Z_" | sort -u); [ -z "$L" ]; ck $? "没有加载失败的资产或数据（远景网格 Z_ 是逐格试探，空格子不算）"; [ -n "$L" ] && echo "$L" | head -8 | cut -c1-220 | sed 's/^/    /'
	find "$W/外壳与片头切换" -name settings.ini | grep -q .; ck $? "设置写在用户目录"; fi
	auto 片头 220 SA_ATT_T -SAAttractTest
	auto 菜单与退出 150 SA_MENU_T -SAMenuTest=walk; if on 菜单与退出; then [ $RC = 0 ]; ck $? "菜单里选“退出”后正常退出"; fi
	auto 地图 170 SA_MAP_T -SAMapTest=ui
	auto 换车 900 SA_SPOT_T -nullrhi -unattended -benchmark -fps=60 -SASpotTest=2 -SAAuto=0
	if python3 -I -c 'import sys; sys.exit("SA_RACE_T".encode("utf-16-le") not in open(sys.argv[1], "rb").read())' "$B"; then auto 赛事存档 200 SA_RACE_T -SARaceTest=save; [ -n "$Q" ] || auto 赛事全流程 900 SA_RACE_T -nullrhi -unattended -benchmark -fps=60 -SALimit=1500 "-SASave=$W/赛事存档目录" -SARaceTest=flow; else echo "没测 赛事（包里没有比赛层走查）"; fi
	if on 跑一圈; then go 跑一圈 300 -nullrhi -unattended -benchmark -fps=60 -SAAuto=1 -SAPace=0.85 -SARoute=1; R=$(grep -aoE 'SA_RESULT.*' "$W/跑一圈.log" | tail -1 | cut -c1-120); echo "$R" | grep -q 'why=done.* hits=0 resets=0'; ck $? "跑一圈：$R"; fi
	if on 撞街具; then go 撞街具 200 -nullrhi -unattended -benchmark -fps=60 -SAPropTest; L="$W/撞街具.log"; R=$(grep -aE 'SA_PT [FV]_' "$L" | grep -ac 36000000); N0=$(grep -acE 'SA_PT [FV]_' "$L"); [ "$N0" -ge 39 ] && [ "$R" = 0 ] && grep -aq 'SA_PT 未复原 0' "$L" && ! grep -aq SA_HULL "$L"; ck $? "撞街具与护栏：$N0 次里穿过去 $R 次，$(grep -aoE 'SA_PT 未复原 [0-9]+' "$L")"; fi   # 独立包里凸包要现场生成，编辑器里测不出来
	if on 女鬼; then go 女鬼 400 -nullrhi -nosound -unattended -benchmark -fps=60 -SAAuto=0 -SANight -SAGhostTest -SAGhostAt=9; L="$W/女鬼.log"; R=$(grep -aoE '轮得到的点 [0-9]+/[0-9]+' "$L" | head -1); echo "$R" | awk '{split($2,a,"/"); exit !(a[1]>0 && a[1]==a[2])}'; ck $? "女鬼每个出现点都开得到：$R"; grep -aq 'SA_GHOST_T 完成 失败 0' "$L"; ck $? "女鬼：$(grep -aoE 'SA_GHOST_T (完成 失败 [0-9]+|失败.*)' "$L" | tail -1 | cut -c1-200)（返回码 $RC）"; fi
	if on 声音; then go 声音 60 -RenderOffscreen -SALimit=30 -SACar=e46gtr; ! grep -aqE 'sound.txt.*(失败|错误)|LogAudio.*Error' "$W/声音.log"; ck $? "声音数据没有报错（听感要人工确认）"; fi
fi
if [ $C = Shipping ]; then
	T=60; [ -n "$Q" ] && T=40; go 正常启动 $T -RenderOffscreen -SAShellTest -SALimit=5 -SABreak=city_inst.bin; [ $RC = 124 ]; ck $? "启动后 $T 秒仍在运行，测试参数 -SALimit=5 等不起作用（返回码 $RC）"
	find "$W/正常启动" -name settings.ini | grep -q .; ck $? "首次运行已写设置，且在用户目录"
	find "$W/正常启动" -name GameUserSettings.ini | grep -q .; ck $? "画质设置在用户目录"
fi
# 缺文件：在副本上删掉一个数据文件（APFS 克隆，不占空间）
if on 缺文件; then cp -Rc "$A" "$W/缺文件.app" 2>/dev/null || cp -R "$A" "$W/缺文件.app"; rm "$W/缺文件.app/Contents/UE/SpeedAwakening/Content/Data/city_inst.bin"; B0=$B; B="$W/缺文件.app/Contents/MacOS/$X"; go 缺文件 60 -nullrhi; [ $RC = 0 ]; ck $? "缺数据文件时不崩溃，无画面模式自行退出（返回码 $RC；有画面时显示中文错误页，按 Esc 退出）"; B=$B0; rm -rf "$W/缺文件.app"; fi
N=$(find "$A" -newer "$W/start" -type f | wc -l | tr -d ' '); [ "$N" = 0 ]; ck $? "游玩不改写程序包（改动 $N 个文件）"; codesign --verify "$A" 2>/dev/null; ck $? "签名仍有效"
echo "SA_WALK 结束 失败 $bad 项"
cat <<'T'
人工走查（两种包都要，双击打开，不带参数）：
 1 程序坞与访达图标、名称“速度觉醒”  2 片头：画面流畅、有配乐，切走窗口再回来音乐渐入  3 按任意键进入，车不自己动
 4 首次运行出现画质提示  5 引擎声、轮胎声、碰撞声、四项音量  6 手柄：震动、拔掉后暂停  7 开到停车点换车，进车库换件
 8 地图设目的地并导航；赛事从开始到结算  9 切低中高三档  10 关于与版权  11 改设置后退出重开，设置还在  12 Cmd+Q 与菜单退出
T
[ $bad = 0 ]
