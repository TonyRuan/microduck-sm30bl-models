"""Rigid near-plane static screens. Body rotation is solved independently at each sample."""
from base import *
import support,by_motor,trimesh as tm,chinmod
from scipy.spatial import ConvexHull
from assemble15 import paths
def pose_duck(label):
    fn=D/'scene'/(label+'.xml')
    p=read(fn.with_suffix('.json'))
    d,x,b=p['d'],p['x'],p['b']
    ws,ns=paths(d,x,b,p.get('boost',False))
    pieces={}
    if d or x:pieces.update({s+'_shin':ws/(s+'_shin.stl') for s in side})
    if b:pieces.update({k:ns/(k+'.stl')for k in ['neck_rear','neck_front']})
    if p['rail']:pieces['trunk']=F/'support/rails/trunk.stl'
    s=support.Duck(chinmod.support_components() if p['lip']else [],xml=fn)
    for i,k in enumerate(s.names):
        if k in pieces:
            V=tm.load(pieces[k]).vertices;s.clouds[i]=V[ConvexHull(V).vertices]
        else:s.clouds[i]+=shift(k,d,x,b)
    for j in range(16):
        ids=np.flatnonzero(s.node==j)
        v=np.vstack([s.clouds[i] for i in ids]);n=np.concatenate([np.full(len(s.clouds[i]),i)for i in ids]);h=ConvexHull(v).vertices;s.group[j]=(v[h],n[h])
    return s
def evaluate(s,n,h,legs=(-10,-20,4),tol=.05):
    s.pose(k=legs,n=n,h=h)
    results=[]
    for row in s.anchors():
        if abs(row[0][1])>.025:continue
        rec=s.loads(row);a=by_motor.balance(s,rec,tol,(0.,),split=True)['results'][0]
        if a['min_peak_nm'] is None:continue
        force={};raw=[]
        for r in a['contacts']:
            k=r['name'];k='foot' if k.endswith('_foot')else k
            force[k]=force.get(k,0)+r['force_N'][2];raw.append(r)
        results.append(dict(n=n,h=h,leg=legs,torque=a['min_peak_nm'],neck=a['motor_Nm'][5],head=a['motor_Nm'][6],bill=a['motor_Nm'][9],axis=a['peak_axis'],contacts=force,pose=rec['pose_qpos'],lower=rec['face_support_clearance']['skin/lower_bill']['gap_mm'],shell=min(rec['face_support_clearance'][k]['gap_mm']for k in ['skin/face','skin/head_L','skin/head_R']),body_pitch=rec['body_pitch_deg'],raw=raw,err=a['root_residual']))
    return min(results,key=lambda r:r['torque'])if results else dict(n=n,h=h,leg=legs,torque=None)
def scan(label):
    s=pose_duck(label)
    a=[evaluate(s,n,h)for n,h in [(5,0),(0,0),(-5,0),(-8,0),(-10,0),(-12,0),(-15,0),(-20,0),(-25,0),(-30,5),(-35,10)]]
    for r in a:
        if r['torque']is None:print(label,r['n'],'no');continue
        print(label,r['n'],r['h'],*[round(r[k],3)for k in ['torque','neck','bill','lower','shell']],r['axis'],{k:round(v,2)for k,v in r['contacts'].items()})
    save(D/'data'/(label+'_support.json'),a)
if __name__=='__main__':
    for label in sys.argv[1:]:scan(label)
