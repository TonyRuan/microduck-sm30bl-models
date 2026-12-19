"""Audit a separate walking reference across motor-torque derating and floor friction."""
import argparse
from concurrent.futures import ProcessPoolExecutor
import hashlib
import json
from pathlib import Path

import mujoco as mj
from robustness import HERE, run


def evaluate(job):
    scene,params,seconds,ratio,mu,cad=job
    m=mj.MjModel.from_xml_path(str(scene))
    if mu is not None:
        floor=m.geom('ground').id
        pairs=(m.pair_geom1==floor)|(m.pair_geom2==floor)
        m.pair_friction[pairs,:2]=mu
        m.geom_friction[(m.geom_contype!=0)|(m.geom_conaffinity!=0),0]=mu
    guard=None
    if cad:
        from cad_guard import CadGuard
        guard=CadGuard()
    case=dict(label=f'motor_{ratio}_floor_{mu}',torque_scale=ratio,mu=mu,velocity=[0.,0.],push=0.,speed_curve=True)
    return run(m,params,seconds,case,guard)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--scene',type=Path,default=HERE.parent/'model/scene.xml')
    parser.add_argument('--params',type=Path,required=True)
    parser.add_argument('--seconds',type=float,default=12.)
    parser.add_argument('--out',type=Path,required=True)
    parser.add_argument('--workers',type=int,default=2)
    parser.add_argument('--cad',action='store_true')
    args=parser.parse_args()
    cases=[(1.,None),(.95,None),(.90,None),(1.,.50),(.90,.50)]
    work=[(args.scene.resolve(),args.params.resolve(),args.seconds,ratio,mu,args.cad) for ratio,mu in cases]
    with ProcessPoolExecutor(args.workers) as pool: results=list(pool.map(evaluate,work))
    data=dict(duration_s=args.seconds,source='Independent pure-Python MuJoCo walking policy. Rated torque and stall-line torque both scale by the indicated fraction. Motoring torque tapers with measured shaft speed each 1 ms step; braking retains rated magnitude. Whole-foot flight detection and every 20 ms detailed CAD checks if enabled.',
              model_sha256=hashlib.sha256((args.scene.parent/'robot.xml').read_bytes()).hexdigest(),
              parameter_sha256=hashlib.sha256(args.params.read_bytes()).hexdigest(),results=results)
    args.out.parent.mkdir(exist_ok=True,parents=True)
    args.out.write_text(json.dumps(data,indent=2)+'\n')
    print([(r['case'],r['seconds'],r['feet_lift_counts'],r['passed'],r['cad_positive_samples']) for r in results])

if __name__=='__main__':main()
