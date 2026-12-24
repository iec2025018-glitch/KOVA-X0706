import sys,os,numpy as np
src=open('replay.py').read().replace("a = ap.parse_args()","a = ap.parse_args(sys.argv[1:])")
g={'__name__':'x'}
exec(compile(src,'replay','exec'),g)
veg=g['veg']; S=g['S']
N=S.N; iy,ix=np.mgrid[0:N,0:N]; x=S.ox+(ix+.5)*S.res; y=S.oy+(iy+.5)*S.res
h=S.h; step=g['step']; known=np.isfinite(h)
gr=(x>2.6)&(x<5.6)&(np.abs(y)<1.5)&known
inrock=((x-6.5)/.26)**2+((y)/.23)**2<=1
leth=gr&(np.nan_to_num(step)>=0.05)&~inrock
thr=veg._thr()
ntot=veg.ntot; ftop=veg.ntop/np.maximum(ntot,1e-9); flow=veg.nlo/np.maximum(ntot,1e-9)
zf_ok=np.where(veg.npass>=.5,veg.zfree,np.nan); spread=(h-veg.zlo)>thr
cond=dict(enough=ntot>=3, ftop_lt=ftop<.5, evid=np.isfinite(zf_ok)|spread, nlow=veg.nlow>=2, por=veg.porous)
for k,v in cond.items(): print(k, 'lethal', np.mean(v[leth]).round(2), 'allgrass-elev', np.mean(v[gr&(h>0.05)]).round(2))
print('lethal n',leth.sum(),' h p50',np.nanmedian(h[leth]).round(3),' ftop p50',np.nanmedian(ftop[leth]).round(2),' ntot p50',np.nanmedian(ntot[leth]).round(1))
s=g['hs']; print('lethal&por', (leth&veg.porous).sum(), 's-h', np.nanmedian((s-h)[leth&veg.porous]))
m=leth&~veg.porous
print('lethal nonpor', m.sum(), 'h p10/50/90', np.nanpercentile(h[m],[10,50,90]).round(3))
print('  of which h<0.05', (m&(h<0.05)).sum())
np.savez('/tmp/claude-1000/s/866732605056/scratchpad/diag.npz', x=x,y=y,h=h,s=s,step=step,ftop=ftop,flow=flow,ntot=ntot,por=veg.porous,zlo=veg.zlo,zf=zf_ok,nlow=veg.nlow)
m=leth&veg.porous
k=np.argwhere(m)[:8]
for (i,j) in k:
    print('cell',round(x[i,j],2),round(y[i,j],2),'h',round(h[i,j],3),'s',round(s[i,j],3),'step',round(step[i,j],3),'nb s', np.round(s[i-1:i+2,j-1:j+2],2).tolist(), 'por', veg.porous[i-1:i+2,j-1:j+2].astype(int).tolist())
