"""Apply independently resliced PETG part masses to the ten-axis model.
Meshes and unit-density part inertia tensors are unchanged. SI except where indicated.
"""
from pathlib import Path
import collections,json
import xml.etree.ElementTree as ET
import mujoco as mj
import numpy as np
D=Path(__file__).resolve().parent
B=D.parents[1]/'biped'
def read(p):return json.loads(p.read_text())
def fmt(xs):return ' '.join(format(x,'.15g') for x in xs)
def save(p,data):p.write_text(json.dumps(data,ensure_ascii=False,indent=2)+'\n')
table=read(B/'mass_table.json')
n=collections.Counter(x['key'] for x in table if x['sliced'])
baseline={x['key']:x['mass_g'] for x in table if x['sliced']}
shell={'body_L','body_R'}
feet={'left_foot','right_foot'}
def profile(kind):
    """Per-piece installed masses in grams. Each printed item is replaced exactly once."""
    def resolve(key):
        if kind=='baseline':return 'baseline'
        if kind in ('grid15','grid35','lines100'):return kind
        if kind in ('struct35','mixed'):
            if key in feet:return 'baseline'
            if key in shell:return 'grid15' if kind=='mixed' else 'baseline'
            return 'grid35'
        raise ValueError(kind)
    return {k:(baseline[k] if resolve(k)=='baseline' else read(D/'stats'/f'{resolve(k)}_{k}.json')['mass']) for k in n}
def recompute(per_piece,save_path=None):
    """Return an in-memory MjModel. Optionally write a sibling XML sharing the original assets."""
    if set(per_piece)!=set(n):raise ValueError('Expected exactly the printed keys')
    root=ET.parse(B/'scene.xml').getroot()
    compiler=root.find('compiler')
    compiler.set('meshdir',str((B/'assets').resolve()))
    source=mj.MjModel.from_xml_path(str(B/'scene.xml'))
    data=mj.MjData(source)
    mj.mj_forward(source,data)
    for body in root.findall('.//body'):
        name=body.get('name')
        rows=[x for x in table if x['body']==name]
        pos=np.array([x['com_cad_mm'] for x in rows])*.001
        mass=np.array([per_piece[x['key']] if x['sliced'] else x['mass_g'] for x in rows])*.001
        center=np.average(pos,weights=mass,axis=0)
        inertia=sum(w*(np.asarray(r['unit_inertia_m2'])+np.eye(3)*(v@v)-np.outer(v,v)) for r,w,v in zip(rows,mass,pos-center))
        i=body.find('inertial')
        a=data.xmat[source.body(name).id].reshape(3,3)
        assert np.allclose(a,np.eye(3))
        i.set('mass',fmt([mass.sum()]))
        i.set('pos',fmt(center-data.xpos[source.body(name).id]))
        i.set('fullinertia',fmt(inertia[[0,1,2,0,0,1],[0,1,2,1,2,2]]))
    def compile_model():return mj.MjModel.from_xml_string(ET.tostring(root,encoding='unicode'))
    m=compile_model()
    d=mj.MjData(m)
    mj.mj_resetDataKeyframe(m,d,m.key('stand').id)
    mj.mj_forward(m,d)
    y=np.array([78.204,-79.386])*.001
    com=d.subtree_com[m.body('torso').id].copy()
    s=(com[1]-y[1])/(y[0]-y[1])
    assert 0<s<1
    qf=np.zeros(m.nv)
    for leg,ratio,cy in zip(['left','right'],[s,1-s],y):
        mj.mj_applyFT(m,d,-m.opt.gravity*ratio*m.body_mass.sum(),np.zeros(3),np.array([com[0],cy,0.]),m.body(leg+'_ankle_link').id,qf)
    j=m.actuator_trnid[:,0]
    tau=(d.qfrc_bias-qf)[m.jnt_dofadr[j]]
    ctrl=d.qpos[m.jnt_qposadr[j]]+np.round(tau,5)/m.actuator_gainprm[:,0]
    assert np.all(np.abs(tau)<m.actuator_forcerange[:,1])
    root.find('keyframe')[0].set('ctrl',fmt(ctrl))
    if save_path is not None:
        p=Path(save_path)
        if p.resolve().parent!=D:raise ValueError('Only in sibling path')
        compiler.set('meshdir','../../biped/assets')
        ET.ElementTree(root).write(p,encoding='utf-8',xml_declaration=True)
        model=mj.MjModel.from_xml_path(str(p))
    else:model=compile_model()
    if per_piece==baseline:
        for what in ['body_mass','body_ipos','body_inertia','key_ctrl']:
            err=np.max(np.abs(getattr(source,what)-getattr(model,what)))
            if err>1.e-8:raise ValueError((what,err))
    return model
def export(kind):
    p=profile(kind)
    model=recompute(p,D/f'{kind}.xml')
    d=mj.MjData(model);key=model.key('stand').id
    mj.mj_resetDataKeyframe(model,d,key);mj.mj_forward(model,d)
    output=dict(printed_g=sum(p[k]*n[k] for k in n),total_g=model.body_mass.sum()*1000,unit_g=p,quantities=dict(n),
                com_mm=(d.subtree_com[model.body('torso').id]*1000).tolist(),
                hold_Nm=(model.actuator_gainprm[:,0]*(model.key_ctrl[key]-d.qpos[7:])).tolist())
    assert abs(output['total_g']-output['printed_g']-sum(x['mass_g'] for x in table if not x['sliced']))<1.e-6
    save(D/f'{kind}.json',output)
    print(kind,round(output['printed_g'],3),round(output['total_g'],3),np.array(output['hold_Nm'])[[3,8]])
if __name__=='__main__':
    for k in ['baseline','struct35','mixed','grid15','grid35','lines100']:
        try:export(k)
        except FileNotFoundError as e:print(k,'not ready',e.filename)
