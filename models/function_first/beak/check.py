from base import *
from make import make,z,top,bottom,holes,cx,cy
import sys,itertools,hashlib
sys.path.insert(0,str(A))
import audit
def scan():
    g=audit.CadGuard()
    ids=[g.names.index('skin/'+k) for k in ('eye_ring','camera_blank','lamp_blank')]
    for i,n in enumerate(g.names):
        if i in ids:continue
        k=n.split('/')[-1]
        if k in audit.files:
            q=n.replace('skin/','').replace('/','__')
            path=D/'cad/head_R.stl' if k=='head_R' else audit.files[k]
            audit.replace(g,i,path,np.array(parts[q]['matrix']))
    for i,k in zip(ids,['guard','spacers','bolts']):
        g.names[i]=k;g.node[i]=g.joint_names.index('head_roll')+1
        audit.replace(g,i,D/'cad'/f'{k}.stl',np.eye(4))
    old=g.pairs[~np.isin(g.pairs,ids).any(axis=1)]
    g.pairs=np.array([[i,j]for i in ids for j in range(len(g.names)) if g.node[j]!=g.node[i]])
    data=read(ROOT/'fit_42/training/model/parameters.json')['joints']
    print(g.joint_names,flush=True)
    Q=np.array([data[k]['joint_range_deg'] for k in g.joint_names])
    phases=[]
    for k in ('neck_pitch','head_pitch','head_yaw','head_roll','mouth'):
        a,b=Q[g.joint_names.index(k)]
        phases.append(np.unique(np.array([a,0,b]) if k=='mouth' else np.r_[np.linspace(a,b,5),0]))
    report={}
    for label,seq in [('walk', np.degrees(np.load(A/'forward/full.npz')['qpos'][:,7:]) ),
                      ('axes', [np.eye(15)[j]*v for j in range(5,10) for v in np.linspace(*Q[j],101)]),
                      ('corners',[np.r_[np.zeros(5),q,np.zeros(5)] for q in itertools.product(*phases)])]:
        hits={}; delta=[]; collided=0
        for q in seq:
            hs=g.contacts(np.radians(q))
            if hs:
                collided+=1
                guard=g.pairs;g.pairs=old
                if not g.contacts(np.radians(q)):delta.append(q[5:10].tolist())
                g.pairs=guard
            for a,b in hs:
                hits.setdefault(a+' & '+b,[]).append(q[5:10].tolist())
        report[label]=dict(count=len(seq),collided=collided,additional_conflicts=delta,hits={k:dict(count=len(v),first=v[:3]) for k,v in hits.items()})
        print(label,collided,len(delta),delta[:3],flush=True)
    return report
def inspect():
    q=make();g=q['guard']
    info={}
    for name in head:
        if name=='head_R': s=q[name]
        else:s=solid(mesh(name))
        if masses[name]['body']=='mouth_link':continue
        for k in ['guard','spacers','bolts']:
            t=q[k]; gap=t.min_gap(s,10)
            if gap<3:
                vol=(s^t).volume()
                print(k,name,round(gap,4),round(vol,5),flush=True)
                info[k+'/'+name]=dict(gap_mm=gap,overlap_mm3=vol)
    moving={n:solid(mesh(n)) for n in head if masses[n]['body']=='mouth_link'}
    for n,s in moving.items():
        best=min((g.min_gap(s.transform(motion(a)[:3]),50),a) for a in np.arange(0,30.01,.5))
        print(n,best,flush=True)
        info['guard/'+n]=dict(gap_mm=best[0],mouth_deg=best[1])
    return info
if __name__=='__main__':
    dst=D/'stats'
    for k,fn in [('clearance',inspect),('motion',scan)]:
        (dst/f'{k}.json').write_text(json.dumps(fn(),indent=2))
