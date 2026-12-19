"""Recompute a standalone scene from individually weighed parts without overwriting the pilot."""
import argparse,json,shutil
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
import mujoco as mj
HERE=Path(__file__).resolve().parent
SRC=HERE/'model'
def read(f):return json.loads(f.read_text())
def write(f,o):f.write_text(json.dumps(o,indent=2)+'\n')
def fmt(xs):return ' '.join(f'{x:.11g}' for x in xs)
def generate(out,changes):
    out=out.resolve()
    if out.exists():raise FileExistsError(f'Use an unused directory: {out}')
    if SRC in out.parents:raise ValueError('Output must be outside model/')
    table=read(SRC/'mass_table.json')
    cfg=read(SRC/'parameters.json')
    xml=ET.parse(SRC/'robot.xml')
    used=set()
    for row in table:
        key=row['name'] if row['name'] in changes else row['key']
        if key not in changes:continue
        used.add(key)
        new=float(changes[key])
        if not (np.isfinite(new) and new>0):raise ValueError(key)
        row['mass_g']=new
    if used!=set(changes):raise ValueError('Unknown or shadowed mass key '+str(set(changes)-used))
    names=cfg['joint_order']
    for name,r in cfg['rigid_bodies'].items():
        rows=[x for x in table if x['body']==name]
        m=np.array([x['mass_g'] for x in rows])*.001
        p=np.array([x['com_cad_mm'] for x in rows])*.001
        center=np.average(p,weights=m,axis=0)
        unit=np.array([x['unit_inertia_m2'] for x in rows])
        inh=sum(w*(I+np.eye(3)*(d@d)-np.outer(d,d)) for w,I,d in zip(m,unit,p-center))
        r.update(mass_kg=float(m.sum()),com_cad_m=center.tolist(),inertia_about_com_kg_m2=inh.tolist())
        origin=cfg['neutral_root_cad_mm'] if name=='torso' else cfg['joints'][name.removesuffix('_link')]['anchor_CAD_mm']
        e=xml.find(f'.//body[@name="{name}"]/inertial')
        e.set('mass',fmt([m.sum()]));e.set('pos',fmt(center-.001*np.array(origin)))
        e.set('fullinertia',fmt(inh[[0,1,2,0,0,1],[0,1,2,1,2,2]]))
    shutil.copytree(SRC,out)
    xml.write(out/'robot.xml',encoding='utf-8',xml_declaration=True)
    model=mj.MjModel.from_xml_path(str(out/'scene.xml'))
    d=mj.MjData(model)
    mj.mj_resetDataKeyframe(model,d,model.key('stand').id)
    mj.mj_forward(model,d)
    center=d.subtree_com[model.body('torso').id].copy()
    # Solve a bilateral vertical load split at the nominal sole centerlines.
    y=np.array(read(HERE/'results/static_loads.json')['cop_mm'])[:,1]*.001
    left=(center[1]-y[1])/(y[0]-y[1])
    if not 0<left<1:raise ValueError('COM outside bilateral centerlines')
    contact=np.zeros(model.nv)
    for s,cy,f in zip(('left','right'),y,(left,1-left)):
        verts=np.array(cfg['sole'][s]['cad_support_polygon_mm'])*.001
        point=np.array([center[0],cy,0.])
        line=np.roll(verts,-1,axis=0)-verts
        r=point[:2]-verts
        cross=line[:,0]*r[:,1]-line[:,1]*r[:,0]
        if cross.min()<-1.e-9 and cross.max()>1.e-9:raise ValueError('Insufficient static support')
        force=-model.opt.gravity*f*model.body_mass.sum()
        mj.mj_applyFT(model,d,force,np.zeros(3),point,model.body(s+'_ankle_link').id,contact)
    j=model.actuator_trnid[:,0]
    hold=np.round((d.qfrc_bias-contact)[model.jnt_dofadr[j]],5)
    if np.any(np.abs(hold)>model.actuator_forcerange[:,1]):raise ValueError('Stand torque exceeds actuator limits')
    ctrl=d.qpos[model.jnt_qposadr[j]]+hold/model.actuator_gainprm[:,0]
    if np.any((ctrl<model.actuator_ctrlrange[:,0])|(ctrl>model.actuator_ctrlrange[:,1])):raise ValueError('Stand needs excessive preload')
    for k,u in zip(names,ctrl):cfg['joints'][k]['ctrl_stand_rad']=float(u)
    xml.find('.//key[@name="stand"]').set('ctrl',fmt(ctrl))
    xml.write(out/'robot.xml',encoding='utf-8',xml_declaration=True)
    final=mj.MjModel.from_xml_path(str(out/'scene.xml'))
    cfg['keyframe']['expected_com_world_m']=center.tolist()
    cfg['total_mass_kg']=float(final.body_mass.sum())
    cfg['payload_g']=next(v['mass_g'] for v in table if v['key']=='cargo')
    cfg['hardware_totals_g']={k:sum(v['mass_g'] for v in table if v['key']==k) for k in ['fasteners','wires']}
    cfg['hardware_totals_g']['combined']=sum(cfg['hardware_totals_g'].values())
    cfg['mass_overrides_g']=changes
    cfg['inertia_method']+=' Mass overrides in grams replace the indicated nominal item masses at unchanged COM locations.'
    write(out/'mass_table.json',table);write(out/'parameters.json',cfg)
    print('kg',cfg['total_mass_kg'],'COM mm',center*1000,'max hold Nm',abs(hold).max())
    return final
if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out',type=Path,required=True)
    parser.add_argument('--grams',type=Path,required=True)
    args=parser.parse_args()
    generate(args.out,read(args.grams))
