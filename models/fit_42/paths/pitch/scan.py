import pitch as q
from pitch import *
st=q.st=BooleanStation()
for i in [16,19,25,28]:
    a,b,d=configuration(i);side=1 if i<25 else -1
    for x,y,z in [(1,0,0),(0,0,1),(0,0,-1),(0,-1,0),(1,-1,0),(.35,-1,0),(1,-.35,0),(.35,-.35,1),(1,0,.4)]:
        vec=np.array([x,side*y,z],float);vec/=np.linalg.norm(vec)
        if vec@d<-.00001:continue
        h=screen(i,vec)
        bad=[x for x in h if not x[0].endswith('_roll_pitch')]
        print(i,(x,y,z),('BLOCKED',bad[0][:2]) if bad else [(p[1].split('/')[-1],round(float(p[3]),1)) for p in h],flush=True)
