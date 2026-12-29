#!/bin/bash
# 车辆图生图：gen_ref.sh 模型 输入前缀 输出前缀 提示词后缀 名称...；同时 6 个
cd "$(dirname "$0")/../.."; set -a; . config/image_api.env; set +a; M=$1; I=$2; O=$3; T=$4; shift 4
printf '%s\n' "$@" | xargs -P 6 -I{} sh -c '.venv/bin/python stage0/scripts/edit_image.py '"$M"' ${SZ:-1536x1024} stage3/ref/'"$I"'{}.png stage3/ref/'"$O"'{}.png stage3/ref/{}'"$T"'.txt 2>&1 | cut -c1-160'
