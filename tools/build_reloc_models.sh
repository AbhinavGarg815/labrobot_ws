#!/usr/bin/env bash
# Rebuild the relocalisation models (weights -> ONNX -> TensorRT).
#   tools/build_reloc_models.sh                  # everything (weights must be in ~/labrobot_models/download/reloc)
#   tools/build_reloc_models.sh --engines-only   # ONNX already there
#   tools/build_reloc_models.sh --engines-only megaloc
set -euo pipefail

M=~/labrobot_models
VENV=~/venvs/reloc_export/bin/python
TRTEXEC=/usr/src/tensorrt/bin/trtexec
HERE="$(cd "$(dirname "$0")" && pwd)"
mkdir -p "$M/engines"

if [[ "${1:-}" == "--engines-only" ]]; then
    shift
else
    (cd "$M" && "$VENV" -I "$HERE/export_reloc_models.py" "$@")
    set --
fi
WANT=("$@")
[[ ${#WANT[@]} -eq 0 ]] && WANT=(aliked lightglue megaloc)

build() {   # onnx engine extra-args...
    local onnx="$1" engine="$2"; shift 2
    echo "== $engine"
    "$TRTEXEC" --onnx="$onnx" --saveEngine="$engine" --fp16 \
        --memPoolSize=workspace:1024 --skipInference "$@" \
        > "${engine%.engine}.build.log" 2>&1 \
        || { echo "FAILED - see ${engine%.engine}.build.log"; return 1; }
    ls -la "$engine"
}

for m in "${WANT[@]}"; do
    case "$m" in
        aliked)
            build "$M/onnx/raco_aliked_480x640_k1024_u8.onnx" \
                  "$M/engines/raco_aliked_480x640_k1024_fp16.engine" ;;
        lightglue)
            build "$M/onnx/lightglue_raco_aliked_k1024.onnx" \
                  "$M/engines/lightglue_raco_aliked_k1024_fp16.engine" \
                --minShapes=keypoints:2x1024x2,descriptors:2x1024x128 \
                --optShapes=keypoints:10x1024x2,descriptors:10x1024x128 \
                --maxShapes=keypoints:16x1024x2,descriptors:16x1024x128 ;;
        megaloc)
            build "$M/onnx/megaloc_322_u8.onnx" "$M/engines/megaloc_322_fp16.engine" \
                --minShapes=image:1x322x322x3 --optShapes=image:1x322x322x3 \
                --maxShapes=image:8x322x322x3 ;;
        *) echo "unknown model $m"; exit 1 ;;
    esac
done
echo "done: $M/engines"
