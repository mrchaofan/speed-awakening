#!/bin/bash
# gen_tiles.sh 输入后缀 输出后缀 提示词 id...：每车 6 块图生图，已有的跳过；8 并发
cd "$(dirname "$0")/../.."; set -a; . config/image_api.env; set +a; I=$1; O=$2; T=$3; shift 3
for k in "$@"; do for t in s0 s1 t0 t1 f r; do [ -s stage3/tiles/${k}_${t}_$O.png ] || echo ${k}_$t; done; done | xargs -P 8 -I{} sh -c '.venv/bin/python stage0/scripts/edit_image.py gpt-image-2.6-sunburst 1536x1024 stage3/tiles/{}_'$I'.png stage3/tiles/{}_'$O'.png '$T' 2>&1 | cut -c1-140'
