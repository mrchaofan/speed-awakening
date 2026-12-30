#!/bin/bash
# 全量重建（夜间 / 发版前用）：full.sh 工作区目录 [起始步]
# 工作区是工程的 APFS 克隆，只在工作区里写数据；正式数据由 city.py 比对通过后才替换。各步顺序与原数据链一致。
# 产物：<工作区>/raw/（gen_city 刚生成、未修补）与 <工作区>/SpeedAwakening/Content/Data/（修补完成）；日志 <工作区>/full.log
set -u; PLD=$(cd "$(dirname "$0")" && pwd); W=$1; cd "$W" || exit 1; P=".venv/bin/python -W ignore"; D=SpeedAwakening/Content/Data; L=$W/full.log; FROM=${2:-}; [ -n "$FROM" ] || : > "$L"
run(){ local n=$1; shift; [ -n "$FROM" ] && { [ "$n" = "$FROM" ] || return 0; FROM=; }; echo "===== $n" >> "$L"; local s=$SECONDS; "$@" >> "$L" 2>&1; local r=$?; echo "== 退出 $r 用时 $((SECONDS-s))s" >> "$L"; [ $r = 0 ] || { echo "$n 失败，见 $L"; exit 1; }; }
run gen $P stage2/scripts/gen_city.py
[ -n "$FROM" ] || { rm -rf raw; cp -Rc "$D" raw; }
run guard $P stage3/scripts/guard_segments.py
run surf $P stage3/scripts/road_surf.py $D raw
run walls $P stage3/scripts/road_walls.py $D raw
[ -n "$FROM" ] || { rm -rf walled; cp -Rc "$D" walled; }
run seal $P stage3/scripts/seal_city.py $D $D
run close $P stage3/scripts/close_city.py $D $D -r raw -t "$W/close_tests"
run cars $P stage3/scripts/settle_cars.py $D
run props $P stage3/scripts/settle_props.py $D
run plinth $P stage3/scripts/plinth.py $D
[ -n "$FROM" ] || { rm -rf mid; cp -Rc "$D" mid; }      # walled、mid 是按格更新（city.py update）用的基准
run clip $P stage3/scripts/road_clip.py $D
run marks $P stage3/scripts/road_marks.py $D
run cut $P stage3/scripts/cut_roads.py cut $D
run split $P stage3/scripts/split_col.py $D
run drape $P stage3/scripts/drape_moves.py $D
run roadchk bash "$PLD/road_scan.sh" $D
run proof $P stage3/scripts/road_proof.py $D
run closed $P stage3/scripts/closed_check.py $D
run spots $P stage3/scripts/make_spots.py write $D
mkdir -p reach; s=$SECONDS; $P stage3/scripts/make_map.py --data $D > map.log 2>&1 & a=$!   # 最后三步互不依赖，同时跑
$P stage3/scripts/zones.py $D > zones.log 2>&1 & b=$!; $P stage3/scripts/reach_audit.py $D -o reach > reach.log 2>&1 & c=$!
wait $a; ra=$?; wait $b; rb=$?; wait $c; rc=$?; for n in map zones reach; do echo "===== $n"; cat $n.log; done >> "$L"; echo "== 退出 $((ra+rb+rc)) 用时 $((SECONDS-s))s" >> "$L"; [ $((ra+rb+rc)) = 0 ] || { echo "小地图 $ra 重置区 $rb 缺口 $rc"; exit 1; }
echo ALLDONE >> "$L"; echo "全量重建完成 $((SECONDS))s"
