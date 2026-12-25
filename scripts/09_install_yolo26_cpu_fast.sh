#!/usr/bin/env bash
set -euo pipefail

# Autonomous Airboat - Fast YOLO26n + OpenCV Installer
# Automatically selects CPU-only PyTorch (~180 MB) when no NVIDIA GPU is detected
# (e.g., VirtualBox VM), saving ~2.3 GB of downloads compared to CUDA wheels.

echo "============================================================"
echo " Fast YOLO26n Installer (Auto CPU / GPU Detection)"
echo "============================================================"

if command -v nvidia-smi >/dev/null 2>&1 && nvidia-smi --query-gpu=name --format=csv,noheader >/dev/null 2>&1; then
  GPU_NAME="$(nvidia-smi --query-gpu=name --format=csv,noheader | head -n1)"
  echo "[INFO] NVIDIA GPU detected: $GPU_NAME"
  echo "[STEP] Installing CUDA-enabled PyTorch + torchvision + ultralytics..."
  pip3 install --user --upgrade torch torchvision ultralytics
else
  echo "[INFO] No NVIDIA GPU detected inside Ubuntu (e.g., VirtualBox VM)."
  echo "[STEP] Installing lightweight CPU-only PyTorch + torchvision (~180 MB)..."
  pip3 install --user --upgrade torch torchvision --index-url https://download.pytorch.org/whl/cpu
  echo "[STEP] Installing ultralytics (YOLO26n support)..."
  pip3 install --user --upgrade ultralytics
fi

echo "[VERIFY] Running quick CV / PyTorch / Ultralytics import check..."
python3 - <<'PY'
import cv2
import torch
import ultralytics
print(f"[PASS] cv2={cv2.__version__}, torch={torch.__version__}, ultralytics={ultralytics.__version__}, cuda_available={torch.cuda.is_available()}")
PY

echo "[DONE] YOLO26n Python environment is ready."
