"""Simulated neck torsion spring only. Requires the adjacent recovery and simulation directories."""
from pathlib import Path
import sys, argparse, json, hashlib
from multiprocessing import Pool
sys.dont_write_bytecode=True
D=Path(__file__).resolve().parent
PACK=D.parent if (D.parent/'recovery/validate_recovery.py').exists() else D.parents[1]/'MicroDuck_SM30BL_P4'
sys.path.insert(0,str(PACK/'recovery'))
import validate_recovery as vr
original=vr.build

def compute(item):
    stiffness,rest,trial=item
    def revised(*a,**kw):
        model=original(*a,**kw)
        j=model.joint('neck_pitch').id
        adr=model.jnt_qposadr[j]
        motor=model.actuator('neck_pitch').id
        model.jnt_stiffness[j]=stiffness
        model.qpos_spring[adr]=rest*vr.RAD
        torque=stiffness*(model.key_qpos[0,adr]-rest*vr.RAD)
        model.key_ctrl[0,motor]+=torque/model.actuator_gainprm[motor,0]
        return model
    vr.build=revised
    try: return vr.verify(trial)
    finally: vr.build=original

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--stiffness',type=float,default=.9)
    p.add_argument('--rest',type=float,default=-17.)
    p.add_argument('--jobs',type=int,default=3)
    p.add_argument('--out',type=Path,default=D/'rerun')
    a=p.parse_args()
    a.out.mkdir(parents=True,exist_ok=True)
    jobs=[(a.stiffness,a.rest,t)for t in vr.tasks(a.out,True)]
    with Pool(a.jobs)as pool: rows=list(pool.imap(compute,jobs))
    table={}
    for name in dict.fromkeys(r['group']for r in rows):
        batch=[r for r in rows if r['group']==name]
        table[name]=dict(tests=len(batch),stood=sum(t['stance_last_second']for t in batch),
            in_envelope=sum(t['returned_inside_envelope']for t in batch),
            neck_exceeds_0p01deg=sum(t['angle_range_deg']['neck_pitch'][0]<-55.01 or t['angle_range_deg']['neck_pitch'][1]>17.01 for t in batch))
    files=[vr.XML,vr.XML.with_suffix('.mass.json'),vr.ROOT/'coach.py',vr.ROOT/'opts.json',Path(vr.__file__),Path(__file__)]
    meta=dict(mujoco=vr.mj.__version__,numpy=vr.np.__version__,stiffness_Nm_rad=a.stiffness,rest_deg=a.rest,sha256={f.name:hashlib.sha256(f.read_bytes()).hexdigest()for f in files})
    vr.save(a.out/'tests.json',dict(meta=meta,summary=table,trials=rows))
    print(table)
if __name__=='__main__':main()
