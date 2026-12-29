#!/bin/bash
cd "$(dirname "$0")/../.."; for i in 1 2; do stage3/scripts/gen_tiles.sh i hd stage3/ref/_hd.txt "$@"; done; for i in 1 2; do stage3/scripts/gen_tiles.sh hd nm stage3/ref/_nrm.txt "$@"; done
for n in hd nm; do .venv/bin/python stage3/scripts/atlas.py join "$@" $n $n; done
