"""fit the OOD model on the Yosemite training patches (vision/dataset/features_s0.5.npz) -> data/ood_rgb.npz"""
import sys, numpy as np, pathlib
sys.path.insert(0, str(pathlib.Path.home() / 'ros2_ws/src/masqiller_perception'))
from masqiller_perception import open_set as O
from masqiller_perception import features as F
d=np.load(pathlib.Path.home()/'swerve_metrics/masqiller_tests/vision/dataset/features_s0.5.npz')
X,y,te=d['X'],d['y'].astype(int),d['split'].astype(bool)
names=list(F.FEATURE_NAMES)
cols=[i for i,n in enumerate(names) if n not in ('log_range',)]   # colour + texture (39 - range)
gcol=names.index('grad_mean')
q=float(sys.argv[1]) if len(sys.argv)>1 else 99.5
o=O.OodModel.fit(X[~te],y[~te],8,cols,gcol,shrink=0.1,q=q)
import cv2
m=cv2.ml.RTrees_load(str(pathlib.Path.home()/'ros2_ws/src/masqiller_perception/models/terrain_rtrees_rgb.yml.gz'))
v=m.getVotes(X[te][:,:39].astype(np.float32),0); lab=v[0].astype(int); P=np.zeros((te.sum(),8)); P[:,lab]=v[1:]
u=o.unknown(X[te], P.argmax(1))
print('thr',round(o.thr,3),'grad_min',round(o.grad_min,3),'test false-unknown',round(u.mean(),4))
for c in range(8): print(c, round(u[y[te]==c].mean(),4))
o.save('data/ood_rgb.npz')
