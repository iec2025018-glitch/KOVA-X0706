"""obstacle-rule false positives on the Yosemite terrain patches (per class), frames regridded from grid_yos.npz"""
import sys, numpy as np, pathlib, cv2
sys.path.insert(0, str(pathlib.Path.home() / 'ros2_ws/src/masqiller_perception'))
from masqiller_perception import open_set as O
NAMES=["dry_meadow","wet_marsh","granite","sand_bank","forest_duff","dirt_trail","asphalt","riverbed"]
d=dict(np.load('data/grid_yos.npz'))
kw={k:float(v) for k,v in (a.split('=') for a in sys.argv[1:])}
use_veg=kw.pop('veg',1.0)>0
m=cv2.ml.RTrees_load(str(pathlib.Path.home()/'ros2_ws/src/masqiller_perception/models/terrain_rtrees_rgb.yml.gz'))
ob=np.zeros(len(d['y']),bool)
sel=np.flatnonzero(d['aug']==0)
v=m.getVotes(d['X'][sel][:,:39].astype(np.float32),0); lab=v[0].astype(int); P=np.zeros((len(sel),8)); P[:,lab]=v[1:]
P/=np.maximum(P.sum(1,keepdims=True),1)
Pall=np.zeros((len(d['y']),8)); Pall[sel]=P
for f in np.unique(d['frame'][sel]):
    s=sel[d['frame'][sel]==f]; R,C=d['row'][s].max()+1,d['col'][s].max()+1
    g={}
    for k in d:
        if k.startswith('g_'):
            a=np.full((R,C),np.nan,np.float32); a[d['row'][s],d['col'][s]]=d[k][s]; g[k[2:]]=a
    veg=np.zeros((R,C),bool); pp=Pall[s]; veg[d['row'][s],d['col'][s]]=(pp.argmax(1)<=1)&(pp.max(1)>0.5)
    o=O.obstacle_mask(g, veg=veg if use_veg else None, **kw)
    ob[s]=o[d['row'][s],d['col'][s]]
lab=(d['y']<255)&(d['aug']==0)
print('kw',kw,'veg',use_veg,'FP rate on labelled terrain',round(ob[lab].mean(),4))
for c in range(8):
    k=lab&(d['y']==c); print(f'  {NAMES[c]:12s} FP {ob[k].mean():.4f}  n {k.sum()}')
