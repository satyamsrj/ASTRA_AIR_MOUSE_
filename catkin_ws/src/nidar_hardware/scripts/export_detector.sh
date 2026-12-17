#!/bin/bash
# Export a survivor-detector checkpoint to NCNN, the format the Jetson runs on its CPU
# (hardware.yaml perception.model). Run it in the DEV container (x86, ultralytics + torch), commit
# the *_ncnn_model directory, rebuild the onboard image.
#
#   catkin_ws/src/nidar_hardware/scripts/export_detector.sh                       # YOLO26s, 640
#   catkin_ws/src/nidar_hardware/scripts/export_detector.sh path/to/best.pt 480   # other model/size
#
# ultralytics needs the pnnx converter. It is not in the dev image; this installs it into a
# throwaway directory (PNNX_DIR) instead of the container's Python.
# fp16 weights: half the size, and NCNN runs fp16 on the Orin's ARMv8.2 cores anyway. Checked
# 2026-10-25 against best.pt on ultralytics' sample images (same letterbox): boxes within 0.1 px,
# same confidences.
# A smaller imgsz is faster and sees less: 640 is the trained size; try 480 only if detect_hz
# cannot be held (the detector logs its latency).
set -e
ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../../.." && pwd)"
MODEL=${1:-$ROOT_DIR/catkin_ws/src/nidar_perception/models/detection/YOLO26S_DRONE_PERSON_V1/best.pt}
IMGSZ=${2:-640}
PNNX_DIR=${PNNX_DIR:-/tmp/nidar_pnnx}
python3 -c "import pnnx" 2>/dev/null || PYTHONPATH="$PNNX_DIR" python3 -c "import pnnx" 2>/dev/null \
    || pip3 install -q --no-deps --target "$PNNX_DIR" pnnx
PYTHONPATH="$PNNX_DIR${PYTHONPATH:+:$PYTHONPATH}" python3 - "$MODEL" "$IMGSZ" <<'PY'
import sys
from ultralytics import YOLO
out = YOLO(sys.argv[1]).export(format="ncnn", imgsz=int(sys.argv[2]), half=True)
print("exported:", out)
PY
OUT="${MODEL%.pt}_ncnn_model"
rm -rf "$OUT/__pycache__" "$OUT/model_ncnn.py"      # pnnx's python helper; the detector does not use it
echo "Point catkin_ws/src/nidar_config/config/hardware.yaml perception.model at $OUT"
