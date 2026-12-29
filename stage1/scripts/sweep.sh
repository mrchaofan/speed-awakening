#!/bin/bash
# 参数扫描，同时最多 2 个进程：每行 "标签 配速 附加参数..."，从标准输入读
cd "$(dirname "$0")/../.."
xargs -P 2 -L 1 bash -c 'r=$(stage1/scripts/run_sim.sh 1 "$1" "$0" "${@:2}" | grep -oE "SA_(RESULT|STUCK).*|Fatal.*"); echo "$0 $1 ${*:2} | $r"'
