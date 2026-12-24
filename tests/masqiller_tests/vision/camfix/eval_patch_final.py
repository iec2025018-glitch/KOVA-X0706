"""patch-level per-class on the Yosemite test split: old RTrees vs new (MLP ctx + OOD unknown + depth obstacle)"""
import sys, numpy as np, pathlib, cv2
sys.path.insert(0, str(pathlib.Path.home() / 'ros2_ws/src/masqiller_perception'))
from masqiller_perception import open_set as O
from masqiller_perception.terrain_model import TerrainClassifier
M = pathlib.Path.home() / 'ros2_ws/src/masqiller_perception/models'
NAMES=["dry_meadow","wet_marsh","granite","sand_bank","forest_duff","dirt_trail","asphalt","riverbed"]
d=dict(np.load('data/grid_yos.npz')); ood=O.OodModel(M/'terrain_ood_rgb.npz')
rt=cv2.ml.RTrees_load(str(M/'terrain_rtrees_rgb.yml.gz')); m=np.load(M/'terrain_mlp_ctx_rgb.npz')
sel=np.flatnonzero((d['aug']==0)&d['split'].astype(bool))
old=np.full(len(d['y']),-1); new=np.full(len(d['y']),-1)
for f in np.unique(d['frame'][sel]):
    s=sel[d['frame'][sel]==f]; R,C=d['row'][s].max()+1,d['col'][s].max()+1
    X=np.zeros((R,C,42),np.float32); X[d['row'][s],d['col'][s]]=d['X'][s]
    g={k[2:]:np.full((R,C),np.nan,np.float32) for k in d if k.startswith('g_')}
    for k in g: g[k][d['row'][s],d['col'][s]]=d['g_'+k][s]
    v=rt.getVotes(X.reshape(-1,42)[:,:39],0); lab=v[0].astype(int); P=np.zeros((R*C,8)); P[:,lab]=v[1:]
    old[s]=P.argmax(1).reshape(R,C)[d['row'][s],d['col'][s]]
    Xc=np.concatenate([X[...,:39],TerrainClassifier.context(X[...,:39])],-1).reshape(-1,78)
    h=(Xc-m['mu'])/m['sd']; h=np.maximum(h@m['W0']+m['b0'],0); h=np.maximum(h@m['W1']+m['b1'],0); z=h@m['W2']+m['b2']
    z=np.exp(z-z.max(1,keepdims=True)); Pm=z/z.sum(1,keepdims=True); pred=Pm.argmax(1)
    unk=ood.unknown(X.reshape(-1,42),pred).reshape(R,C); pr=pred.reshape(R,C); cf=Pm.max(1).reshape(R,C)
    ob=O.obstacle_mask(g,veg=(~unk)&(pr<=1)&(cf>0.5))
    nw=np.where(ob,9,np.where(unk,8,pr)); new[s]=nw[d['row'][s],d['col'][s]]
lab=(d['y']<255)&(d['aug']==0)&d['split'].astype(bool); y=d['y']
print(f"{'class':12s} {'old acc':>8s} | {'new acc':>8s} {'unknown':>8s} {'obstacle':>8s} {'wrong':>7s} {'acc|labelled':>12s}  n")
T=np.zeros(6)
for c in list(range(8))+['all']:
    k=lab if c=='all' else lab&(y==c)
    a_old=(old[k]==y[k]).mean(); a_new=(new[k]==y[k]).mean(); u=(new[k]==8).mean(); o=(new[k]==9).mean(); w=1-a_new-u-o
    print(f"{('ALL' if c=='all' else NAMES[c]):12s} {a_old:8.3f} | {a_new:8.3f} {u:8.3f} {o:8.3f} {w:7.3f} {a_new/max(1-u-o,1e-9):12.3f}  {k.sum()}")
