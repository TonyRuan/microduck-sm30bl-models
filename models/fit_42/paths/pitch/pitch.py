"""Two-plane assembly checks for SM30BL roll to pitch bridges, dimensions in mm."""
from pathlib import Path
import sys,json,itertools
import numpy as np
import trimesh as tm
import manifold3d as md
import fcl
P=Path(__file__).resolve().parent
R=P.parents[1];ROOT=R.parent
sys.path.insert(0,str(R/'print/audit'))
from penetration import BooleanStation
from open_heads import solid
from join import gather,clashes
from bolt_access import ports,OUT,read
from verify import transform_for
layout=read(OUT/'frame/placement.json')
routes={r['seq']:r for r in read(R/'print/audit/routes.json')}
def configuration(i):
    row=routes[i]
    return gather(st,row['moving']),gather(st,row['fixed']),np.array(row['direction'])
def check(i,delta,skip=False):
    A,B,d=configuration(i)
    lo,hi=st.low[A]+delta,st.high[A]+delta
    possible=np.all(np.minimum(hi[:,None,:],st.high[B])-np.maximum(lo[:,None,:],st.low[B])>.0001,axis=2)
    for a,b in zip(*np.where(possible)):
        x,y=A[a],B[b]
        if skip and st.names[x].endswith('_roll_pitch'):continue
        st.solids[x].setTranslation(delta)
        result=fcl.collide(st.solids[x],st.solids[y],fcl.CollisionRequest(),fcl.CollisionResult())
        st.solids[x].setTranslation(np.zeros(3))
        if result:yield (x,y)
def screen(i,d,skip=False):
    hits={}
    for step in np.r_[.1,.25,.5,1,2,3,4,5,6,7,8,10,12,14,17,20,np.arange(23,155,3)]:
        for x,y in check(i,d*step,skip):hits.setdefault((x,y),[]).append(step)
    return [(st.names[x],st.names[y],min(steps),max(steps)) for (x,y),steps in hits.items()]
def main():
    for seq in [16,19,25,28]:
        a,b,n=configuration(seq)
        for d in ([n,np.array([0.,0.,1.])] if seq in (16,25) else [n]):
            print(seq,d,screen(seq,d),flush=True)
    for name in ('left_roll_pitch','left_hip_roll/F02_moving_fork','left_hip_pitch/F02_moving_fork'):
        t=st.mesh(st.names.index(name));print(name,t.bounds)
        if name=='left_roll_pitch':
            for j in ('left_hip_roll','left_hip_pitch'):
                T=np.array(layout['joints'][j]['matrix']);print(j,T,t.copy().apply_transform(np.linalg.inv(T)).bounds)
if __name__=='__main__':
    st=BooleanStation();main()
