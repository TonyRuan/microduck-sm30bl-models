"""In-memory SM30BL quadruped mass sensitivity, never writes the source model.

make(kind='baseline',joint_g=None,recalibrate=False,out=None) -> mujoco.MjModel.
All nominal masses refer to the current platform_compare/quad/scene.xml.
Only XML mass and optional keyframe ctrl attributes change, besides mesh path.
"""
from pathlib import Path
import json, math, os, xml.etree.ElementTree as ET
import numpy as np
import mujoco as mj

D=Path(__file__).resolve().parent
P=D.parents[1]
SOURCE=P/'quad'/'scene.xml'
KINDS=('baseline','mix','base','stress','lean')
DEFAULT_G={'F01':12.2902,'F02':8.934,'F03':2.6825,'F04':.3642}
body_keys={'torso':['belly','deck','electronics_allowance','bulkhead','side_block','side_block','bulkhead','side_block','side_block'],
           'roll_link':['roll_span','roll_upright'],'pitch_link':['thigh_core','thigh_rib','thigh_rib'],
           'knee_link':['lower_core','lower_stem','foot_pad']}
def masses(kind):
    if kind not in KINDS:raise ValueError('kind must be one of '+str(KINDS))
    rows=json.loads((D/'fixtures.json').read_text())
    origin={k:d['mass_per_g'] for k,d in rows.items()}
    if kind=='baseline':return origin
    data=json.loads((D/(('base' if kind=='stress' else kind)+'_slices.json')).read_text())
    grams={x['name']:x['mass'] for x in data['parts']}
    grams['deck']=grams['belly']
    grams['foot_pad']=origin['foot_pad']
    if set(grams)!=set(origin):raise ValueError('Missing or extra proxy masses')
    if kind=='stress':return {k:max(v,origin[k]) for k,v in grams.items()}
    return grams

def delta_parts(joint_g):
    chosen={}
    for name,value in (joint_g or {}).items():
        key=name.split('_')[0]
        if key not in DEFAULT_G or key in chosen or not math.isfinite(float(value)) or float(value)<=0:raise ValueError(name)
        chosen[key]=float(value)
    delta={k:chosen.get(k,m)-m for k,m in DEFAULT_G.items()}
    return {'case':delta['F01']+delta['F04'],'fork':delta['F02']+delta['F03']}

def preload(m):
    d=mj.MjData(m)
    mj.mj_resetDataKeyframe(m,d,m.key('stand').id);mj.mj_forward(m,d)
    ids=['FL','FR','RL','RR']
    points=np.stack([d.site(n+'_sole').xpos.copy() for n in ids])
    com=d.subtree_com[m.body('torso').id]
    A=np.vstack((np.ones(4),points[:,:2].T))
    weight=-m.opt.gravity[2]*m.body_mass.sum()
    force=np.linalg.lstsq(A,weight*np.array([1.,*com[:2]]),rcond=None)[0]
    if force.min()<=0:raise ValueError('static load split not supported')
    applied=np.zeros(m.nv)
    for n,p,z in zip(ids,points,force):
        mj.mj_applyFT(m,d,[0.,0.,z],np.zeros(3),p,m.body(n+'_knee_link').id,applied)
    j=m.actuator_trnid[:,0]
    tau=(d.qfrc_bias-applied)[m.jnt_dofadr[j]]
    ctrl=d.qpos[m.jnt_qposadr[j]]+tau/m.actuator_gainprm[:,0]
    if np.any(np.abs(tau)>m.actuator_forcerange[:,1]) or np.any(ctrl<m.actuator_ctrlrange[:,0]) or np.any(ctrl>m.actuator_ctrlrange[:,1]):
        raise ValueError('stand requires excessive torque or command')
    return ctrl

def make(kind='baseline',joint_g=None,recalibrate=False,out=None):
    prescribed=masses(kind);delta=delta_parts(joint_g)
    xml=ET.parse(SOURCE);root=xml.getroot()
    assets=P/'quad'/'assets'
    root.find('compiler').set('meshdir',str(assets))
    count={'case':0,'fork':0}
    for body in root.findall('.//body'):
        name=body.get('name')
        keys=body_keys[name if name=='torso' else name[3:]]
        ordered=[g for g in body.findall('geom') if g.get('class') not in ('detail','collision')]
        if len(ordered)!=len(keys):raise ValueError('changed CAD grouping for '+name)
        for key,g in zip(keys,ordered):
            if key=='electronics_allowance' or kind=='baseline':continue
            g.set('mass','%.13g'%(prescribed[key]*.001))
        for g in body.findall('geom'):
            if g.get('class')!='collision':continue
            tag=g.get('name').split('_')[-1];count[tag]+=1
            if delta[tag]:
                g.set('mass','%.13g'%(float(g.get('mass'))+.001*delta[tag]))
    if count!={'case':12,'fork':12}:raise ValueError(count)
    m=mj.MjModel.from_xml_string(ET.tostring(root,encoding='unicode'))
    if recalibrate:
        u=preload(m)
        root.find('.//key[@name="stand"]').set('ctrl',' '.join('%.15g'%v for v in u))
        m.key_ctrl[m.key('stand').id]=u
    if out is not None:
        out=Path(out).resolve()
        if out==SOURCE.resolve():raise ValueError('source is immutable')
        out.parent.mkdir(exist_ok=True,parents=True)
        root.find('compiler').set('meshdir',os.path.relpath(assets,out.parent))
        xml.write(out,encoding='utf-8',xml_declaration=True)
    return m
if __name__=='__main__':
    for key in KINDS:
        m=make(key,recalibrate=True)
        print(key,round(m.body_mass.sum(),6),np.round(m.key_ctrl[0,:3],6))
