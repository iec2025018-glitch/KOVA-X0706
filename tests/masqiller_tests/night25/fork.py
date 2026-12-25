exec(open('bbox.py').read().split('for n,l in links.items():\n    if l.find')[0])
import sys
tree=ET.parse(sys.argv[1]); root=tree.getroot()
for l in root.findall('link'):
    n=l.get('name')
    if not n.endswith('_wheel_carrier'): continue
    pts=[]
    for v in links[n].findall('visual'):
        f=v.find('geometry/mesh').get('filename'); import glob; f=glob.glob(os.path.expanduser('~/ros2_ws/src/masqiller_description/meshes/**/')+os.path.basename(f),recursive=True)[0]
        V=stl(f)*np.array([float(x) for x in v.find('geometry/mesh').get('scale','1 1 1').split()]); M=T(v.find('origin')); pts.append(V@M[:3,:3].T+M[:3,3])
    V=np.vstack(pts); ax=np.zeros(3)   # carrier frame = wheel axis
    low=V[V[:,2]<V[:,2].min()+0.004]; sel=V[(V[:,1]>=low[:,1].min()-0.001)&(V[:,1]<=low[:,1].max()+0.001)&(V[:,2]<0.0)]
    lo,hi=sel.min(0),sel.max(0)
    c=ET.SubElement(l,'collision'); c.set('name',n+'_plate')
    ET.SubElement(c,'origin',xyz=' '.join(f'{x:.4f}' for x in (lo+hi)/2),rpy='0 0 0'); ET.SubElement(ET.SubElement(c,'geometry'),'box',size=' '.join(f'{x:.4f}' for x in hi-lo))
    print(n,'box size',(hi-lo).round(3).tolist(),'centre',((lo+hi)/2).round(3).tolist(),'bottom above ground',round((lo[2]+W(n)[2,3])*1000,1),'mm')
tree.write(sys.argv[2])
