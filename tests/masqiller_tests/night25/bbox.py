import xml.etree.ElementTree as ET, numpy as np, sys, struct, os, re
exec(open('audit.py').read().split('tot=0')[0])
def stl(p):
    b=open(p,'rb').read(); n=struct.unpack('<I',b[80:84])[0]
    a=np.frombuffer(b[84:84+50*n],dtype=np.dtype([('n','<f4',3),('v','<f4',(3,3)),('a','<u2')]))
    return a['v'].reshape(-1,3).astype(float)
for n,l in links.items():
    if l.find('collision') is not None: continue
    for v in l.findall('visual'):
        m=v.find('geometry/mesh')
        if m is None: continue
        f=m.get('filename').replace('package://masqiller_description',os.path.expanduser('~/ros2_ws/src/masqiller_description')).replace('file://','')
        s=np.array([float(x) for x in m.get('scale','1 1 1').split()])
        V=stl(f)*s; M=T(v.find('origin')); V=V@M[:3,:3].T+M[:3,3]
        lo,hi=V.min(0),V.max(0); Vw=V@W(n)[:3,:3].T+W(n)[:3,3]
        print(f'{n:28s} size {(hi-lo).round(3).tolist()} centre {((hi+lo)/2).round(3).tolist()} world z {Vw[:,2].min():.3f}..{Vw[:,2].max():.3f} |y| {np.abs(Vw[:,1]).max():.3f}')
