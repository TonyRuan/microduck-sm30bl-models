"""Compare sampled independent limits and confirm flat-sole paired ankle commands."""
from verify import Checker,items_for
from layout import ROOT,OUT,read,dump
import numpy as np

def compare():
    old=read(ROOT/'compact/outputs/frame/motion-check.json')['isolated']
    new=read(OUT/'motion-check.json')['isolated']
    records={}
    for n in new:
        prev=[old[n][s]['last_clear_test_deg'] for s in ('-1','1')]
        now=[new[n][s]['last_clear_test_deg'] for s in ('-1','1')]
        records[n]=dict(prior_deg=prev,reduced_deg=now,covers_prior=now[0]<=prev[0] and now[1]>=prev[1])
    dump(OUT/'range-comparison.json',dict(all_previous_independent_ranges_retained=all(p['covers_prior'] for p in records.values()),joints=records))

def paired_ankles():
    j=read(OUT/'placement.json')['joints'];c=Checker(j,items_for(j));seen={}
    for angle in np.arange(-12.,12.01,.5):
        hits=c.collisions({'left_ankle':angle,'right_ankle':-angle})
        if hits:seen[str(angle)]=hits
    out=dict(poses=49,degree_range=[-12.,12.],step_degrees=.5,collision_pairs=seen)
    dump(OUT/'ankle-sweep.json',out)

if __name__=='__main__':
    import argparse
    arg=argparse.ArgumentParser(description=__doc__)
    arg.add_argument('--only',choices=['ranges','ankles'])
    options=arg.parse_args()
    if options.only!='ankles':compare()
    if options.only!='ranges':paired_ankles()
