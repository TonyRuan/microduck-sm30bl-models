"""A new standing keyframe, no changes to mass, geom, motor dynamics or joint range."""
from pathlib import Path
import xml.etree.ElementTree as ET
import json, numpy as np, mujoco as mj, os
D=Path(__file__).resolve().parent
ROOT=D.parents[1]
TRAIN=ROOT/'fit_42/training'
BASE=ROOT/'weight_review/evaluation/one_face_keep_hips.xml'
def fmt(a):return ' '.join('%0.14g'%v for v in a)
def gen(flex,src=BASE,prefix="stand"):
    doc=ET.parse(src)
    directory=doc.find("compiler").attrib.pop("meshdir","")
    for elem in doc.findall('asset/mesh'):
        elem.set('file',os.path.relpath((src.parent/directory/elem.get('file')).resolve(),D))
    m=mj.MjModel.from_xml_path(str(src))
    d=mj.MjData(m);mj.mj_resetDataKeyframe(m,d,0);mj.mj_forward(m,d)
    key=doc.find('.//key[@name="stand"]')
    joints=m.actuator_trnid[:,0];qa=m.jnt_qposadr[joints]
    sites=[m.site(s+'_sole').id for s in ['left','right']]
    feet=d.site_xpos[sites].copy(); before=d.site_xmat[sites].copy()
    shift=np.zeros(15)
    shift[2:5]=-flex*np.array([1,2,1]);shift[12:15]=-shift[2:5]
    d.qpos[qa]+=np.deg2rad(shift)
    mj.mj_forward(m,d)
    d.qpos[:3]+=feet[0]-d.site_xpos[sites[0]]
    mj.mj_forward(m,d)
    np.testing.assert_allclose(d.site_xpos[sites],feet,atol=1.e-9)
    np.testing.assert_allclose(d.site_xmat[sites],before,atol=1.e-9)
    com=d.subtree_com[m.body('torso').id].copy()
    y=np.array(json.loads((TRAIN/'results/static_loads.json').read_text())['cop_mm'])[:,1]*.001
    split=(com[1]-y[1])/(y[0]-y[1])
    contact=np.zeros(m.nv)
    for s,cy,part in zip(['left','right'],y,[split,1-split]):
        mj.mj_applyFT(m,d,-m.opt.gravity*part*m.body_mass.sum(),np.zeros(3),np.array([com[0],cy,0.]),m.body(s+'_ankle_link').id,contact)
    hold=np.round((d.qfrc_bias-contact-d.qfrc_spring)[m.jnt_dofadr[joints]],5)
    ctrl=d.qpos[qa]+hold/m.actuator_gainprm[:,0]
    print(flex,com.round(4),hold.round(3))
    assert (abs(hold)<.980665).all() and (ctrl>=m.actuator_ctrlrange[:,0]).all() and (ctrl<=m.actuator_ctrlrange[:,1]).all()
    key.set('ctrl',fmt(ctrl));key.set('qpos',fmt(d.qpos))
    dst=D/f'{prefix}{flex}.xml'
    doc.getroot().set('model',f'sm30bl_stand{flex}')
    doc.write(dst,encoding='utf-8',xml_declaration=True)
    box=json.loads((TRAIN/'model/walk_limits_deg.json').read_text())
    # Shift the same sized leg-pitch windows by the changed neutral posture, leaving other boundaries intact.
    box={k:(np.array(l)+int(v)).tolist() for (k,l),v in zip(box.items(),shift)}
    assert list(box)==[m.actuator(i).name for i in range(15)]
    assert (np.radians(np.array(list(box.values())))[shift!=0,0]>=m.jnt_range[joints[shift!=0],0]-1.e-8).all()
    assert (np.radians(np.array(list(box.values())))[:,1]<=m.jnt_range[joints,1]+1.e-8).all()
    dst.with_suffix('.json').write_text(json.dumps(box,indent=2))
    return dst
if __name__=='__main__':
    for f in [6,10,14]: gen(f)
