#!/bin/bash
# Build the open-vocabulary detector used by object_safety (words in open_vocab_words.py, pipes included).
# Needs a venv ~/.venvs/masq_det with: torch torchvision (CPU), ultralytics, onnx, onnxslim, onnxruntime, ultralytics/CLIP.
# Licences: Ultralytics code and YOLOE weights are AGPL-3.0; MobileCLIP (text encoder, ~600 MB, export only) has Apple's
# licence. Neither is committed to this repo; the model stays on the machine that built it.
set -e
D=$HOME/masqiller_models/open_vocab; mkdir -p "$D"; cd "$D"
"$HOME/.venvs/masq_det/bin/python" "$(dirname "$(readlink -f "$0")")/export_yoloe.py"
