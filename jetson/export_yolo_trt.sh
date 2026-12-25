#!/usr/bin/env bash
# Two-stage TensorRT export (NOT TESTED on hardware).
#   on the development PC:  bash jetson/export_yolo_trt.sh onnx best.pt
#   on the Jetson Nano:     bash jetson/export_yolo_trt.sh engine best.onnx
set -euo pipefail
STAGE="${1:?usage: $0 onnx|engine <model file>}"
MODEL="${2:?model file required}"
case "$STAGE" in
  onnx)
    yolo export model="$MODEL" format=onnx imgsz=416 simplify=True opset=12 ;;
  engine)
    /usr/src/tensorrt/bin/trtexec --onnx="$MODEL" --fp16 --saveEngine="${MODEL%.onnx}.engine" ;;
  *)
    echo "unknown stage: $STAGE" >&2; exit 1 ;;
esac
echo "If a YOLO26n layer fails on TensorRT 8.2, repeat with yolo11n.pt."
echo "Container alternative: ultralytics/ultralytics:latest-jetson-jetpack4"
