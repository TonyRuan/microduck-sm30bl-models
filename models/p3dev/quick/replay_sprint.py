"""Replay the supplied 320 ms reference with the original MuJoCo verification code.

Example from this folder:
python replay_sprint.py ../MicroDuck_SM30BL_P3/simulation --params F2.json --out repeat
"""
from pathlib import Path
import argparse
import hashlib
import json
import sys

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('simulation', type=Path)
    parser.add_argument('--params', type=Path, default=Path(__file__).with_name('sprint.json'))
    parser.add_argument('--out', type=Path, default=Path('sprint_check'))
    parser.add_argument('--extra-seeds', type=int, nargs='*', default=[])
    parser.add_argument('--trace', action='store_true')
    args=parser.parse_args()
    sim=args.simulation.resolve()
    sys.path.insert(0,str(sim))
    import verify
    out=args.out.resolve()
    out.mkdir(parents=True, exist_ok=True)
    verify.O=out
    params=args.params.resolve()
    cfg=json.loads(params.read_text())
    assert cfg['period_s']==cfg['parameters'][0]==.32
    assert cfg['pitch_trim']==12.7
    scenes=[(0,1.),(5,1.),(10,1.),(0,.85),(5,.9),(-5,1.),(-10,1.),(-5,.9)]
    replay=[(lag,ratio,None) for lag,ratio in scenes]+[(lag,1.,seed) for lag in (-5,-10) for seed in args.extra_seeds]
    runs=[]
    files=[sim/f for f in ('balance.xml','feedback.py','verify.py','bounds.json')]+[params]
    hashes={f.name:hashlib.sha256(f.read_bytes()).hexdigest() for f in files}
    for lag,ratio,seed in replay:
        scene=('balance',str(params.with_suffix('')),ratio,lag,.75,0,0,2)
        result=verify.run(scene, args.trace and lag==0 and ratio==1., 60, seed)
        result['profile']=params.stem
        runs.append(result)
        verify.save(out/'sprint_report.json',{'files':hashes,'runs':runs})
if __name__=='__main__':
    main()
