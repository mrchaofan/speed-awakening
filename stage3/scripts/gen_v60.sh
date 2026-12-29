#!/bin/bash
# 网关恢复后补齐一辆车全套素材：四视图 → 分割 → 图集 → 细化 → 法线。用法 gen_v60.sh id
cd "$(dirname "$0")/../.."; k=$1; M=gpt-image-2.6-sunburst
for i in $(seq 90); do [ -s stage3/ref/v_$k.png ] && break; SZ=2172x1448 stage3/scripts/gen_ref.sh $M tpl_ v_ "" $k | tail -1 | cut -c1-90; [ -s stage3/ref/v_$k.png ] || sleep 60; done
[ -s stage3/ref/v_$k.png ] || { echo "放弃：网关一直未恢复"; exit 1; }
for i in $(seq 20); do [ -s stage3/ref/seg_$k.png ] && break; stage3/scripts/gen_ref.sh $M v_ seg_ _seg $k | tail -1; [ -s stage3/ref/seg_$k.png ] || sleep 30; done
echo "四视图与分割图完成"
