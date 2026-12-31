#!/bin/bash
# YOLOX-tiny (COCO), official release of Megvii-BaseDetection/YOLOX, Apache-2.0. Not committed to the repo (20 MB).
set -e
D=${1:-$HOME/masqiller_models/coco_detector}; mkdir -p "$D"
curl -fsSL -o "$D/yolox_tiny.onnx" https://github.com/Megvii-BaseDetection/YOLOX/releases/download/0.1.1rc0/yolox_tiny.onnx
echo "427cc366d34e27ff7a03e2899b5e3671425c262ea2291f88bb942bc1cc70b0f7  $D/yolox_tiny.onnx" | sha256sum -c -
