#!/bin/bash
# 行人四视图图生图：gen_people.sh 模型 名称...；in_{名}.png + {名}.txt → out_{名}.png；同时 6 个
cd "$(dirname "$0")/../.."; set -a; . config/image_api.env; set +a; M=$1; shift
printf '%s\n' "$@" | xargs -P 6 -I{} sh -c '.venv/bin/python stage0/scripts/edit_image.py '"$M"' 1536x1024 stage2/people/in_{}.png stage2/people/out_{}.png stage2/people/{}.txt 2>&1 | cut -c1-200'
