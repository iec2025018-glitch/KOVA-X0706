import os, sys, json
sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from open_vocab_words import CLASSES, PROMPTS
from ultralytics import YOLOE
m = YOLOE('yoloe-11s-seg.pt'); m.set_classes(CLASSES, m.get_text_pe(CLASSES))
out = m.export(format='onnx', imgsz=640, opset=17, simplify=True)
os.replace(out, 'masq_yoloe_s.onnx')   # run from the model directory
json.dump(dict(prompts=CLASSES, names=[PROMPTS[c] for c in CLASSES]), open('masq_yoloe_s.classes.json', 'w'))
