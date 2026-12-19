"""Replay identical deterministic poses in both whole-assembly collision models."""
import argparse,importlib.util,sys
from pathlib import Path
import json
import numpy as np
import verify
from layout import ROOT,OUT,read,dump

def pose_list(j):
    rng=np.random.default_rng(3287);groups={}
    for amp in (2,4,8,12):
        groups[str(amp)]=[{k:float(rng.uniform(max(0 if k=='mouth' else r['original_range_deg'][0],-amp),min(r['original_range_deg'][1],amp))) for k,r in j.items()} for _ in range(100)]
    return groups

def configuration(folder):
    base=ROOT/folder/'outputs'; frame=base/'frame'
    verify.BASE=base;verify.OUT=frame
    j=read(frame/'placement.json')['joints']
    c=verify.Checker(j,verify.items_for(j))
    return j,c

def run():
    name='replay-baseline.json';f=OUT/name
    if not f.exists():
        j,old=configuration('compact'); poses=pose_list(j)
        ref={a:[old.collisions(p) for p in qq] for a,qq in poses.items()}
        dump(f,ref)
    else:ref=read(f)
    j,new=configuration('compact_small');poses=pose_list(j);result={}
    for a,qq in poses.items():
        add=[];restored=[];count=0
        for i,q in enumerate(qq):
            old=ref[a][i];now=new.collisions(q)
            count+=not now
            if not old and now:add.append(dict(id=i,pose=q,pairs=now))
            if old and not now:restored.append(i)
        result[a]=dict(tested=len(qq),old_pass=sum(not r for r in ref[a]),new_pass=count,lost=len(add),
              original_pass_now_contact=add,previously_blocked_now_clear=restored)
        print(a,'old,new,loss,regained',result[a]['old_pass'],count,len(add),len(restored),flush=True)
    dump(OUT/'matched-pose-replay.json',result)
if __name__=='__main__':run()
