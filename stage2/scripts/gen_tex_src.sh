#!/bin/bash
# 批量生图：gen_tex_src.sh 模型 名称...；密钥只从 config/image_api.env 进环境变量；同时 6 个
cd "$(dirname "$0")/../.."; set -a; . config/image_api.env; set +a; M=$1; shift
printf '%s\n' "$@" | xargs -P 6 -I{} sh -c 's=1024x1024; case {} in mural|windows|shops) s=1536x1024;; esac; .venv/bin/python stage0/scripts/gen_image.py '"$M"' $s stage2/tex_src/{}.png stage2/tex_src/{}.txt 2>&1 | cut -c1-200'
