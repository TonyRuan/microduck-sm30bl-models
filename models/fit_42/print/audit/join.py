"""Explore insertion of rigid subassemblies along the bolt axis in their neutral pose."""
import json
from pathlib import Path
import numpy as np
import fcl
from bolt_access import ports,Station,HERE

def label(name):
    key=name.removeprefix('skin/').split('/')[0]
    return key.removeprefix('thigh/')

def gather(station,labels):
    return np.array([i for i,name in enumerate(station.names) if label(name) in labels and not name.endswith('_port_heads')],dtype=int)

def clashes(st,A,B,delta):
    lo,hi=st.low[A]+delta,st.high[A]+delta
    possible=np.all(np.minimum(hi[:,None,:],st.high[B])-np.maximum(lo[:,None,:],st.low[B])>.0001,axis=2)
    for i,j in zip(*np.where(possible)):
        a=A[i];b=B[j]
        st.solids[a].setTranslation(np.array(delta))
        hit=fcl.collide(st.solids[a],st.solids[b],fcl.CollisionRequest(),fcl.CollisionResult())
        st.solids[a].setTranslation(np.zeros(3))
        if hit:return (st.names[a],st.names[b])
    return None

def transit(st,A,B,n):
    steps=np.r_[.1,.5,np.arange(1,121,.8)]
    for step in steps:
        d=clashes(st,A,B,step*n)
        if d:return dict(step_mm=step,pair=d)
    return None

if __name__=='__main__':
    st=Station()
    entries=json.loads((HERE/'order.json').read_text())
    members={k:{k} for p in entries for k in (p['joint'],p['receiver'])}
    mounting={(p['joint'],name):p for name,p in ports()}
    results=[]
    for entry in entries:
        joint=entry['joint'];part=entry['receiver']
        if members[joint]==members[part]:continue
        A=gather(st,members[part]);B=gather(st,members[joint])
        p=mounting[(joint,part)]; n=np.array(p['normal'])
        issue=transit(st,A,B,n)
        if issue:print(joint,part,issue,flush=True)
        results.append(dict(seq=entry['seq'],moving=sorted(members[part]),fixed=sorted(members[joint]),direction=n.tolist(),blocked=issue))
        new=members[joint]|members[part]
        for key in new:members[key]=new
    (HERE/'joint_translation.json').write_text(json.dumps(results,indent=2)+'\n')
