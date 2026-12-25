import xml.etree.ElementTree as ET, numpy as np, sys
r=ET.parse(sys.argv[1]).getroot()
links={l.get('name'):l for l in r.findall('link')}
J={j.find('child').get('link'):j for j in r.findall('joint')}
def rpy(a):
    R,P,Y=a; cr,sr,cp,sp,cy,sy=np.cos(R),np.sin(R),np.cos(P),np.sin(P),np.cos(Y),np.sin(Y)
    return np.array([[cy*cp,cy*sp*sr-sy*cr,cy*sp*cr+sy*sr],[sy*cp,sy*sp*sr+cy*cr,sy*sp*cr-cy*sr],[-sp,cp*sr,cp*cr]])
def T(o):
    M=np.eye(4)
    if o is not None:
        M[:3,:3]=rpy([float(v) for v in o.get('rpy','0 0 0').split()]); M[:3,3]=[float(v) for v in o.get('xyz','0 0 0').split()]
    return M
def W(n):
    if n not in J: return np.eye(4)
    j=J[n]; return W(j.find('parent').get('link'))@T(j.find('origin'))
tot=0; com=np.zeros(3); bad=[]
for n,l in links.items():
    i=l.find('inertial')
    if i is None: continue
    m=float(i.find('mass').get('value')); tot+=m; com+=m*(W(n)@T(i.find('origin')))[:3,3]
    I=i.find('inertia'); g=lambda k:float(I.get(k,0))
    e=np.linalg.eigvalsh([[g('ixx'),g('ixy'),g('ixz')],[g('ixy'),g('iyy'),g('iyz')],[g('ixz'),g('iyz'),g('izz')]])
    if m<=0 or e[0]<=0 or e[0]+e[1]<e[2]*(1-1e-6): bad.append((n,m,e.round(8).tolist()))
print(f'links {len(links)} mass {tot:.3f} kg  CoM (base frame, all joints 0) {(com/tot).round(3).tolist()}')
print('bad inertia:',bad or 'none')
W_=[n for n in links if n.endswith('_wheel')]
P=np.array([W(n)[:3,3] for n in W_]); print('wheel centres x',P[:,0].round(3).tolist(),'y',P[:,1].round(3).tolist(),'z',P[:,2].round(3).tolist())
cnt=0
for n,l in links.items():
    for c in l.findall('collision'):
        g=c.find('geometry')[0]; cnt+=1
        p=(W(n)@T(c.find('origin')))[:3,3]
        print(f'  col {n:30s} {g.tag:8s} {dict(g.attrib)} at {p.round(3).tolist()}')
nc=[n for n,l in links.items() if l.find('collision') is None and l.find('visual') is not None]
print('collision shapes',cnt,'| visual links without collision:',len(nc)); print(' ',nc)
