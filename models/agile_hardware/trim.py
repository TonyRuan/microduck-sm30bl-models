from pathlib import Path
import json,numpy as np, mujoco as mj, xml.etree.ElementTree as ET
D=Path(__file__).resolve().parent
y=np.array(json.loads((D.parent/'fit_42/training/results/static_loads.json').read_text())['cop_mm'])[:,1]*.001
def preload(m,d):
 com=d.subtree_com[m.body('torso').id].copy()
 split=(com[1]-y[1])/(y[0]-y[1]);contact=np.zeros(m.nv)
 for s,cy,part in zip(['left','right'],y,[split,1-split]):
  mj.mj_applyFT(m,d,-m.opt.gravity*part*m.body_mass.sum(),np.zeros(3),np.array([com[0],cy,0.]),m.body(s+'_ankle_link').id,contact)
 return (d.qfrc_bias-contact-d.qfrc_spring)[m.jnt_dofadr[m.actuator_trnid[:,0]]]
def trim(fn):
 m=mj.MjModel.from_xml_path(str(fn));d=mj.MjData(m);mj.mj_resetDataKeyframe(m,d,0);mj.mj_forward(m,d)
 hold=preload(m,d)
 print(fn.stem,m.body_mass.sum(),m.nu,d.ncon,d.subtree_com[1],hold.round(3),[(m.geom(c.geom1).name,m.geom(c.geom2).name,round(1e3*c.dist,3))for c in d.contact if not any('sole_'in m.geom(i).name for i in c.geom)][:8])
 ctrl=d.qpos[m.jnt_qposadr[m.actuator_trnid[:,0]]]+np.round(hold,5)/m.actuator_gainprm[:,0]
 assert (abs(hold)<.980665).all() and (ctrl>=m.actuator_ctrlrange[:,0]).all() and (ctrl<=m.actuator_ctrlrange[:,1]).all()
 if fn.stem=='original': np.testing.assert_allclose(ctrl,m.key_ctrl[0],atol=1e-6);return
 doc=ET.parse(fn)
 doc.find('.//key').set('ctrl',' '.join('%.14g'%v for v in ctrl))
 doc.write(fn,encoding='utf-8',xml_declaration=True)
if __name__=='__main__':
 for fn in [D.parent/'duck_torque/run/original.xml',D/'model/full.xml',D/'model/pod.xml']:trim(fn)
