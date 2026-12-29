#!/bin/bash
# 从现有曲面和车身标定重建。NB=1 跳过建模和游戏导出，NR=1 跳过渲染。
# QA=1 跑完整几何回归。由 ue.sh 单独导入游戏，避免编辑模型时自动修改正在打开的 UE 项目。
set -euo pipefail
cd "$(dirname "$0")/../.."
export PATH="$PWD/.venv/bin:$PATH"
export PYTHONPATH="$PWD/stage3/scripts:$PWD/stage2/scripts${PYTHONPATH:+:$PYTHONPATH}"
export OPENBLAS_NUM_THREADS=1 VECLIB_MAXIMUM_THREADS=1 OMP_NUM_THREADS=1
export CHK=1 SA_CHECK_DIR="$PWD/stage3/build/check"
export SA_WORKERS="${SA_WORKERS:-2}"
P="${PYTHON:-$PWD/.venv/bin/python}"
S=stage3/scripts
if [[ $# == 0 ]]; then
    echo '用法示例  bash stage3/scripts/all.sh e46gtr p993  或  bash stage3/scripts/all.sh --all'
    exit 0
fi
all=0
if [[ "$1" == --all ]]; then
    all=1
    set -- $("$P" -c "import json;print(*json.load(open('stage3/车型档案.json')))")
fi
"$P" - "$@" <<'PY'
import sys,json
from pathlib import Path
keys=sys.argv[1:]
assert keys and len(set(keys))==len(keys) and not set(keys)-set(json.load(open('stage3/车型档案.json'))),keys
for k in keys:
    f=Path('Models/Cars')/k/'surface.json'
    assert json.loads(f.read_text())['id']==k,f
PY
if [[ -z "${NB:-}" ]]; then
    mkdir -p "$SA_CHECK_DIR"
    for id in "$@"; do
        builder=build_car
        if [[ "$id" == v60 ]]; then builder=v60; fi
        SURFACE_JSON="$PWD/Models/Cars/$id/surface.json" "$P" "$S/$builder.py" "$id"
        "$P" "$S/modelize.py" "$id"
    done
    "$P" "$S/assembled_glb.py" "$@"
    if [[ "$all" == 1 ]]; then
        "$P" -c 'import modelize;modelize.rims()'
        "$P" "$S/export_cars.py"
    else
        "$P" "$S/export_cars.py" "$@"
    fi
fi
if [[ "${QA:-0}" == 1 ]]; then
    for job in meshcheck partcheck intake_check lamp_check assembly_check lodcheck; do
        "$P" "$S/$job.py" "$@"
    done
    "$P" "$S/custom_wheels_check.py"
    "$P" "$S/source_check.py"
    node "$S/glb_verify.cjs"
    B=$("$P" -c 'import review;print(review.renderer())')
    "$B" -b --factory-startup -t 4 --python-exit-code 1 -P "$S/bl_reimport.py" -- "$@"
    "$P" "$S/quality_summary.py" --strict
    if [[ -z "${NB:-}" ]]; then "$P" "$S/engine_check.py"; fi
fi
if [[ -z "${NR:-}" ]]; then
    if [[ -n "${V:-}" ]]; then
        read -r -a views <<<"$V"
        "$P" "$S/review.py" "$@" --modes "${MODES:-gray,day}" --views "${views[@]}"
    else
        "$P" "$S/review.py" "$@" --modes "${MODES:-gray,day,zebra,open,night,ex,kit,bay}"
    fi
fi
