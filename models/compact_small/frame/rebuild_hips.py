"""Remachine the two swept pelvis carriers from their registered, pre-trunk-fit stock."""
import argparse
from pathlib import Path
from hip_running_fit import build
from layout import OUT,read
from verify import items_for

def main():
    arg=argparse.ArgumentParser(description=__doc__)
    arg.add_argument('--refit-trunk',action='store_true',help='Recalculate service space for a changed trunk geometry')
    opts=arg.parse_args()
    state=read(OUT/'placement.json')
    full=items_for(state['joints'])
    stock=Path(__file__).resolve().parents[1]/'reference/hip_prefit'
    for side in ('left','right'):
        name=side+'_yaw_roll'
        negative=None if opts.refit_trunk else stock/(side+'_swept_clearance.npz')
        build(side,state,full,trunk_only=True,stock=stock/(name+'.stl'),negative_input=negative)

if __name__=='__main__':main()
