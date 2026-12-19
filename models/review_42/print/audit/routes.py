"""Diagnostic of rigid-body approaches, excluding already installed port screw heads.

A failed trial only falsifies that route, never all orders or articulated insertions.
"""
import itertools
import json
import numpy as np
from join import HERE,Station,gather,clashes

def directions(normal):
    yield normal
    for n in range(1,4):
        for p in itertools.product([-1.,0.,1.],repeat=3):
            r=np.array(p)
            if np.sum(r!=0)!=n or np.dot(r,normal)<-1e-6 or np.dot(r,normal)>.9999*np.linalg.norm(r):continue
            yield r/np.linalg.norm(r)
    phi=np.pi*(3.-np.sqrt(5.))
    for k in range(144):
        z=2*(k+.5)/144-1;radius=np.sqrt(1-z*z)
        u=np.array([radius*np.cos(k*phi),radius*np.sin(k*phi),z])
        if np.dot(u,normal)>0:yield u

def attempt(st,trial):
    A=gather(st,trial['moving']); B=gather(st,trial['fixed'])
    n=np.array(trial['direction'])
    answers=[]
    choices=list(directions(n))
    if trial['seq'] in (13,22):choices.insert(0,np.array([.01,0.,1.])/np.sqrt(1.0001))
    for direct in choices:
        high=st.high[A].max(axis=0); low=st.low[A].min(axis=0)
        blo=st.low[B].min(axis=0);bhi=st.high[B].max(axis=0)
        v=np.where(abs(direct)<1e-9,1e-9,direct)
        finish=min(((np.where(v>0,bhi-low,blo-high))/v))
        if finish<0:continue
        # early rejection, then smaller increments for potentially successful paths
        failed=False
        for step in np.r_[.25,.6,1.,1.8,3.,5.,8.,12.,18.,24.,np.arange(30,finish,7),np.arange(.1,finish,.5)]:
            if step>finish:continue
            result=clashes(st,A,B,direct*step)
            if result:
                failed=True
                answers.append(dict(step=float(step),direction=direct.tolist(),pair=result))
                break
        if not failed:
            return dict(route=direct.tolist(),distance=float(finish),best=None)
    return dict(route=None,best=sorted(answers,key=lambda r:-r['step'])[:3])

if __name__=='__main__':
    st=Station()
    data=json.loads((HERE/'joint_translation.json').read_text())
    for trial in data:
        result=attempt(st,trial);trial.update(result)
        print(trial['seq'],np.round(result['route'],2) if result['route'] else ('blocked',result['best'][0] if result['best'] else 'n/a'),flush=True)
    (HERE/'routes.json').write_text(json.dumps(data,indent=2)+'\n')
