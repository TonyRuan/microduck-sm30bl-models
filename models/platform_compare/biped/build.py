"""Strip only the five head actuators, their links and the neck-side moving parts."""
from pathlib import Path
import numpy as np, mujoco as mj, json, xml.etree.ElementTree as et, shutil
D=Path(__file__).resolve().parent
T=D.parents[1]/'fit_42'/'training'
read=lambda f:json.loads((T/f).read_text())
def fmt(a):return ' '.join(map(str,a))
def build():
    r=et.parse(T/'model/robot.xml').getroot()
    r.set('model','SM30BL_biped_10')
    scene=et.parse(T/'model/scene.xml').getroot()
    r.find('asset').extend(list(scene.find('asset')))
    r.find('worldbody').extend(list(scene.find('worldbody')))
    torso=r.find(".//body[@name='torso']")
    for item in list(torso):
        if 'neck_pitch' in item.get('name',''):torso.remove(item)
    geoms={x.get('name') for x in r.findall('.//geom')}
    for pair in list(r.find('contact')):
        a,b=pair.get('geom1'),pair.get('geom2')
        # A single convex hull over the cut-out tray conflicts with both yaw bridges
        # even at nominal stand. The actual nonconvex meshes are verified separately.
        if a not in geoms or b not in geoms or (a=='col_rear_tray' and b in ('col_left_yaw_roll','col_right_yaw_roll')):
            r.find('contact').remove(pair)
    act=r.find('actuator')
    for a in list(act)[5:10]:act.remove(a)
    k=r.find('keyframe')[0]
    for key,start in [('qpos',12),('ctrl',5)]:
        q=k.get(key).split();del q[start:start+5];k.set(key,' '.join(q))
    directory=D/'assets';directory.mkdir(exist_ok=True)
    meshes={x.get('mesh') for x in r.findall('.//geom')}
    for mesh in list(r.find('asset').findall('mesh')):
        if mesh.get('name') not in meshes:
            r.find('asset').remove(mesh)
        else:
            shutil.copy2(T/'model/assets'/mesh.get('file'),directory/mesh.get('file'))
    valid={b.get('name') for b in r.findall('.//body')}
    table=[x for x in read('model/mass_table.json') if x['body'] in valid and not x['name'].startswith('neck_pitch__')]
    (D/'mass_table.json').write_text(json.dumps(table,indent=2)+'\n')
    mass=[x for x in table if x['body']=='torso']
    w=np.array([x['mass_g']*.001 for x in mass]);p=np.array([x['com_cad_mm'] for x in mass])*.001
    c=np.average(p,axis=0,weights=w)
    f=sum(u*(np.array(x['unit_inertia_m2'])+np.eye(3)*np.dot(v,v)-np.outer(v,v)) for u,v,x in zip(w,p-c,mass))
    i=torso.find('inertial');i.set('mass',str(w.sum()));i.set('pos',fmt(c-[0,0,.18]))
    i.set('fullinertia',fmt(f[[0,1,2,0,0,1],[0,1,2,1,2,2]]))
    file=D/'scene.xml'
    et.indent(r)
    et.ElementTree(r).write(file,encoding='utf-8',xml_declaration=True)
    m=mj.MjModel.from_xml_path(str(file));d=mj.MjData(m)
    mj.mj_resetDataKeyframe(m,d,m.key('stand').id);mj.mj_forward(m,d)
    y=np.array(read('results/static_loads.json')['cop_mm'])[:,1]*.001
    com=d.subtree_com[m.body('torso').id].copy();s=(com[1]-y[1])/(y[0]-y[1])
    qf=np.zeros(m.nv)
    for leg,ratio,cy in zip(['left','right'],[s,1-s],y):
        mj.mj_applyFT(m,d,-m.opt.gravity*ratio*m.body_mass.sum(),np.zeros(3),np.array([com[0],cy,0.]),m.body(leg+'_ankle_link').id,qf)
    j=m.actuator_trnid[:,0];tau=(d.qfrc_bias-qf)[m.jnt_dofadr[j]]
    k.set('ctrl',fmt(d.qpos[m.jnt_qposadr[j]]+np.round(tau,5)/m.actuator_gainprm[:,0]))
    et.ElementTree(r).write(file,encoding='utf-8',xml_declaration=True)
    limits=read('model/walk_limits_deg.json')
    (D/'walk_limits_deg.json').write_text(json.dumps({m.joint(k).name:limits[m.joint(k).name] for k in j},indent=2)+'\n')
    print('DOF, mass, COM mm, static estimate',m.nu,m.body_mass.sum(),com*1000,np.round(tau,4))
if __name__=='__main__':build()
