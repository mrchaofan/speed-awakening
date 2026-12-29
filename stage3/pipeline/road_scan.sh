#!/bin/bash
# 整张路面静态检查（不开车）：road_scan.sh 数据目录。坏三角、台阶 >1 cm、法线偏离 >5° 任何一项不为 0 就失败
set -e; H=$(cd "$(dirname "$0")/../.." && pwd); B=$(mktemp -d /tmp/road_scan.XXXX); trap 'rm -rf "$B"' EXIT
clang++ -O3 -std=c++17 "$H/stage3/scripts/road_scan.cpp" -o "$B/scan"
"$H/.venv/bin/python" -W ignore - "$H/stage3/scripts" "$1" "$B/t.bin" <<'P'
import sys; sys.path[:0]=[sys.argv[1]]; import numpy as np, citybin as cb
np.concatenate([m.tri() for k,m in cb.read_mesh(sys.argv[2]+"/city_mesh.bin").items() if k.startswith("C_drive")]).astype("<f8").tofile(sys.argv[3])
P
"$B/scan" "$B/t.bin" 5 "$B/p.txt" | tee "$B/o"
grep -qE '坏三角\(高<1cm且倾斜\) 0 .*台阶 >1cm 0 .*偏离坡面 >5° 0 ' "$B/o" || { echo "路面有问题的点："; head -40 "$B/p.txt"; exit 1; }
