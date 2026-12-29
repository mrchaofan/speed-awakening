#!/bin/bash
# render.sh 车型 [r,g,b 或 auto] [视角...]，保留 /tmp/r_车型.png 旧入口。
set -eu
cd "$(dirname "$0")/../.."
k=$1
shift
color=${1:-auto}
if [ "$#" -gt 0 ]; then shift; fi
if [ "$#" -eq 0 ]; then set -- fq rq; fi
exec .venv/bin/python stage3/scripts/review.py "$k" --legacy --out /tmp --modes day --color "$color" --views "$@"
