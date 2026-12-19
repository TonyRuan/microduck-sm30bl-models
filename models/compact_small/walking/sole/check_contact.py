"""Compare nominal ground and timestep variants with the exact same feedback policy."""
import argparse
import json
from pathlib import Path
import shutil
import sys
from tempfile import TemporaryDirectory
import xml.etree.ElementTree as ET

import mujoco as mj
import numpy as np

WALK=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(WALK))
from learning.policy import WavePolicy
from verify_walk import sole_vertices


def evaluate(folder, label, dtype, use_legacy, seconds, median_static=False):
    p=folder/label
    p.mkdir()
    try:(p/'assets').symlink_to(WALK/'model/assets',target_is_directory=True)
    except OSError:shutil.copytree(WALK/'model/assets',p/'assets')
    shutil.copyfile(WALK/'model/scene.xml',p/'scene.xml')
    model_xml=(WALK/'sole/reference_hip_only.xml') if use_legacy else (WALK/'model/robot.xml')
    tree=ET.parse(model_xml);tree.find('option').set('timestep',str(dtype));tree.write(p/'robot.xml')
    m=mj.MjModel.from_xml_path(str(p/'scene.xml'));d=mj.MjData(m)
    mj.mj_resetDataKeyframe(m,d,m.key('stand').id);mj.mj_forward(m,d)
    feet=[sole_vertices(m,side) for side in ('left','right')]
    policy=WavePolicy(m);policy.reset(d)
    initial=d.subtree_com[1].copy()
    n=round(seconds/dtype);hold=round(.02/dtype)
    clear=np.empty((n,2));loaded=np.empty((n,2));force=np.empty((n,2));drift=[];fit=0.
    ground=m.geom('ground').id
    gs={i:j for j,side in enumerate(('left','right')) for i in range(m.ngeom)
        if m.geom(i).name.startswith(side+'_sole_') or m.geom(i).name==side+'_foot_shell'}
    positive=np.all(m.body_inertia[1:]>0) and np.all(m.body_mass[1:]>0)
    physical=np.all(m.body_inertia[1:].sum(axis=1)[:,None]-2*m.body_inertia[1:]>-1e-10)
    for i in range(n):
        if i%hold==0 and not median_static:d.ctrl[:]=policy.act(d)
        mj.mj_step(m,d)
        for j,(g,verts) in enumerate(feet):
            clear[i,j]=d.geom_xpos[g,2]+np.min(verts@d.geom_xmat[g].reshape(3,3)[2])
        fn=np.zeros(2);buf=np.zeros(6)
        for j,c in enumerate(d.contact):
            a,b=c.geom
            if ground!=a and ground!=b:continue
            foot=gs.get(b if a==ground else a)
            if foot is not None:
                mj.mj_contactForce(m,d,j,buf);fn[foot]+=max(buf[0],0)
        force[i]=fn
        loaded[i]=fn>3.
    penetration=np.maximum(-1000*clear[loaded.astype(bool)],0.)
    return dict(scene=label,physics_dt_s=dtype,steps=n,
                timestep_subdivides_servo_tick=bool(np.isclose(dtype*hold,.02)),mass_kg=float(m.body_mass.sum()),
                positive_mass_and_inertias=bool(positive and physical),
                n_angular_actuators=m.nu,n_hinge_joints=int(np.sum(m.jnt_type==mj.mjtJoint.mjJNT_HINGE)),
                max_swing_height_mm=(clear.max(axis=0)*1000).tolist(),max_ground_penetration_mm=(-clear.min(axis=0)*1000).tolist(),
                loaded_sole_penetration_quantiles_mm=dict(zip(('p50','p95','p99','max'),np.percentile(penetration,[50,95,99,100]).tolist())),
                final_com_delta_m=(d.subtree_com[1]-initial).tolist(),peak_vertical_ground_force_N=force.max(axis=0).tolist(),
                mean_ground_load_last_2s_N=force[-round(2/dtype):].mean(axis=0).tolist())


if __name__=='__main__':
    ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('--seconds',type=float,default=12)
    ap.add_argument('--out',type=Path,default=WALK/'sole/comparison.json')
    args=ap.parse_args()
    with TemporaryDirectory() as tmp:
        variants=[('hip_only',.002,True,False),('corrected',.001,False,False),('half_step',.0005,False,False),('static',.001,False,True)]
        rows=[evaluate(Path(tmp),name,dt,old,args.seconds if not static else 8.,static) for name,dt,old,static in variants]
    args.out.parent.mkdir(parents=True,exist_ok=True)
    args.out.write_text(json.dumps(dict(method='Actual CAD foot vertices; max over every physics sample. Plane z=0; loaded if foot normal force >3 N. Same C feedback controller, no push, from stand; static uses fixed stand targets.',results=rows),indent=2)+'\n')
    for row in rows:print(row['scene'],row['loaded_sole_penetration_quantiles_mm'],row['final_com_delta_m'])
