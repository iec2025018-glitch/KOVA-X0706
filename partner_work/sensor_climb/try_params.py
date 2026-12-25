import json,sys
B=json.load(open('partner_work/sensor_climb/params.json')); p6,p4=B['60'],B['40']; S=sys.argv[1]
for n,(b,w,y,o) in {'a':(p6,-.011,-20,.034),'b':(p6,-.03,-22,.034),'c':(p6,-.06,-25,.034),'d':(p4,-.06,-25,.034),'e':(p6,.02,-18,.034)}.items():
    q=list(b); q[12:15]=[w,y,o]; json.dump({'40':q,'60':q},open(f'{S}/p_{n}.json','w'))
