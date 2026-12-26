exec(open('bbox.py').read().split('for n,l in links.items():\n    if l.find')[0])
import matplotlib; matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.collections import PolyCollection
def tris(n):
    out=[]
    for v in links[n].findall('visual'):
        m=v.find('geometry/mesh')
        if m is None: continue
        f=m.get('filename').replace('package://masqiller_description',os.path.expanduser('~/ros2_ws/src/masqiller_description'))
        V=stl(f)*np.array([float(x) for x in m.get('scale','1 1 1').split()]); M=T(v.find('origin')); V=V@M[:3,:3].T+M[:3,3]
        out.append((V@W(n)[:3,:3].T+W(n)[:3,3]).reshape(-1,3,3))
    return np.vstack(out) if out else np.zeros((0,3,3))
car=tris('front_left_wheel_carrier'); wh=tris('front_left_wheel'); ax0=W('front_left_wheel')[:3,3]
low=car[(car[:,:,2].min(1)<0.0135+0.012)]
plate=car[(car[:,:,1].mean(1)-ax0[1]>0.050)&(car[:,:,2].max(1)<0.042)]
fig,ax=plt.subplots(figsize=(10,6),dpi=130)
def add(t,c,z):
    ax.add_collection(PolyCollection((t[:,:,[0,2]]-[ax0[0],0])*1000,facecolors=c,edgecolors=c,linewidths=.3,zorder=z))
add(car,'#9aa4ad',1); add(wh,'#333333',2); add(plate,'#e0412f',3)
ax.axhline(0,color='black',lw=2); ax.text(-75,-7,'floor',fontsize=11)
ax.annotate('',xy=(100,13),xytext=(100,0),arrowprops=dict(arrowstyle='<->',color='#e0412f',lw=2))
ax.text(104,4,'MEASURE THIS\n13 mm in the CAD',color='#e0412f',fontsize=12,fontweight='bold')
ax.annotate('the part in question (red)',xy=(75,20),xytext=(70,75),fontsize=12,color='#e0412f',arrowprops=dict(arrowstyle='->',color='#e0412f'))
ax.annotate('wheel (tyre)',xy=(-25,25),xytext=(-85,60),fontsize=12,arrowprops=dict(arrowstyle='->'))
ax.annotate('fork / bracket holding the wheel (grey)',xy=(0,82),xytext=(-70,105),fontsize=12,arrowprops=dict(arrowstyle='->'))
ax.annotate('front of rover',xy=(160,115),xytext=(95,115),fontsize=12,arrowprops=dict(arrowstyle='->'),va='center')
ax.set_xlim(-95,175); ax.set_ylim(-12,125); ax.set_aspect('equal'); ax.axis('off')
ax.set_title('Front left wheel, seen from the side (outside of the rover)',fontsize=13)
plt.tight_layout(); plt.savefig('fork_to_measure.png')
