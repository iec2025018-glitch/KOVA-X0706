exec(open('bbox.py').read().split('for n,l in links.items():\n    if l.find')[0])
n=sys.argv[2]; l=links[n]; pts=[]
for v in l.findall('visual'):
    m=v.find('geometry/mesh')
    f=m.get('filename').replace('package://masqiller_description',os.path.expanduser('~/ros2_ws/src/masqiller_description')).replace('file://','')
    V=stl(f)*np.array([float(x) for x in m.get('scale','1 1 1').split()]); M=T(v.find('origin')); V=V@M[:3,:3].T+M[:3,3]
    tri=V.reshape(-1,3,3)
    for t in tri:   # sample each triangle surface
        r=np.random.default_rng(0).random((60,2)); r=np.where(r.sum(1,keepdims=True)>1,1-r,r)
        pts.append(t[0]+r[:,:1]*(t[1]-t[0])+r[:,1:]*(t[2]-t[0])); pts.append(t)
P=np.vstack(pts)@W(n)[:3,:3].T+W(n)[:3,3]
ax=W(n.replace('wheel_carrier','wheel'))[:3,3]; print('wheel axis',ax.round(3))
for a in np.arange(-0.04,0.12,0.01):
    s=P[(P[:,0]-ax[0]>=a)&(P[:,0]-ax[0]<a+0.01)]
    if len(s):
        low=s[s[:,2]<s[:,2].min()+0.003]
        print(f'dx {a*1000:4.0f}..{a*1000+10:4.0f} mm  lowest z {s[:,2].min()*1000:5.1f} mm  at y-offset {(low[:,1].min()-ax[1])*1000:5.0f}..{(low[:,1].max()-ax[1])*1000:4.0f} mm  wheel surface z {("-" if abs(a+0.005)>0.04 else round((0.04-(0.04**2-(a+0.005)**2)**.5)*1000,1))}')
