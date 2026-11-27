#!/bin/bash
set -euo pipefail
cd -- "$(dirname -- "$0")"
export LD_LIBRARY_PATH="$PWD:${LD_LIBRARY_PATH:-}"
for asset in project model.ncnn.param model.ncnn.bin; do
    [ -f "$asset" ] || { echo "缺少文件: $asset"; exit 1; }
done
chmod +x ./project
exec ./project
