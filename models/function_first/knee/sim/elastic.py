"""Tension-only knee tendons and 12-g per leg hardware, with static gravity trim."""
from pathlib import Path
import numpy as np, os,sys, json,xml.etree.ElementTree as ET
D=Path(__file__).resolve().parent
AH=D.parents[2]/'agile_hardware'
BASE=AH/'model/full.xml'
sys.path.insert(0,str(AH))
def fmt(v):return ' '.join('%.14g'%x for x in v)
def lump(body,points):
    i=body.find('inertial');m0=float(i.get('mass'));p0=np.fromstring(i.get('pos'),sep=' ')
    t=np.fromstring(i.get('fullinertia'),sep=' ')
    inertia=t[np.array([[0,3,4],[3,1,5],[4,5,2]])]
    pts=[(m0,p0),*points]
    m=sum(x[0] for x in pts);com=sum(w*p for w,p in pts)/m
    for w,p in pts:
        v=p-com
        inertia+=w*((v@v)*np.eye(3)-np.outer(v,v))
    assert np.linalg.eigvalsh(inertia).min()>0
    i.set('mass',str(m));i.set('pos',fmt(com));i.set('fullinertia',fmt(inertia[[0,1,2,0,0,1],[0,1,2,1,2,2]]))
def apply(doc,k=380.,free=.023,add_mass=True):
    """k in N/m of both parallel strands together. free in m of anchor-centre distance."""
    root=doc.getroot() if hasattr(doc,'getroot') else doc
    tend=root.find('tendon')
    if tend is None:tend=ET.SubElement(root,'tendon')
    for side,sign in [('left',1.),('right',-1.)]:
        hip=root.find('.//body[@name="'+side+'_hip_pitch_link"]')
        knee=hip.find('body[@name="'+side+'_knee_link"]')
        a=np.fromstring(knee.get('pos'),sep=' ')+np.array([.037,sign*.0778,.0075])
        b=np.array([-.007,sign*.0778,.014])
        if add_mass:
            lump(hip,[(.005,a)])
            lump(knee,[(.003,b),(.004,np.array([0,sign*.0673,0]))])
        line=ET.SubElement(tend,'spatial',name=side+'_knee_assist',stiffness=str(k),springlength=fmt([0,free]),width='.001',rgba='.9 .32 .08 1')
        for body,offset,letter in [(hip,a,'A'),(knee,b,'B')]:
            name=side+'_knee_eye_'+letter
            ET.SubElement(body,'site',name=name,pos=fmt(offset),size='.0018',rgba='.9 .5 .18 1')
            ET.SubElement(line,'site',site=name)
    return doc
def write(name,k,free):
    from trim import trim
    doc=ET.parse(BASE);apply(doc,k,free)
    for a in doc.findall('asset/mesh'):a.set('file',os.path.relpath(BASE.parent/a.get('file'),D))
    p=D/(name+'.xml');ET.indent(doc);doc.write(p,encoding='utf-8',xml_declaration=True)
    trim(p)
    return p
def run(pair):
    import forward as f
    import mujoco as mj
    name,k,free,ratio=pair
    scene=BASE if k is None else write(name,k,free)
    e=f.Trial(scene,ratio,0);m=e.model;d=e.data
    joints=np.array([m.joint(s+'_knee').id for s in ['left','right']]);v=m.jnt_dofadr[joints]
    hold=(m.actuator_gainprm[[3,13],0]*(d.ctrl[[3,13]]-d.qpos[m.jnt_qposadr[joints]])).tolist()
    standby=d.qfrc_spring[v].tolist()
    data=np.loadtxt(D.parent/'spring.csv',delimiter=',',skiprows=1)
    force=(k or 0)*np.maximum(0,data[:,4]/1000-free)
    torque=force*data[:,5]/1000
    if k is not None:
        assert m.ntendon==2
        for i in np.arange(len(data)):
            d.qpos[m.jnt_qposadr[joints]]=np.radians(data[i,:2])
            mj.mj_forward(m,d)
            np.testing.assert_allclose(d.ten_length,data[i,4]/1000,atol=1e-10)
            np.testing.assert_allclose(d.qfrc_spring[v],[-torque[i],torque[i]],atol=1e-9)
    r=f.benchmark(scene,20.,ratio,0,D/name)
    result={key:r[key] for key in ['mass_kg','seconds','reason','detail','dx_m','dy_m','any_leg_hit_pct','leg_sum_square_Nm2','alternations','out_of_bounds_ms','ratio']}
    result.update(case=name,k_N_m=k,free_m=free,hold_Nm=hold,static_assist_Nm=standby,max_force_N=float(max(force)),max_opposing_torque_Nm=float(max(torque)),opposing_at_deg=float(data[torque.argmax(),0]))
    result['knee_rms_Nm']=[r['axes'][s+'_knee']['rms_Nm'] for s in ['left','right']]
    result['knee_hit_pct']=[r['axes'][s+'_knee']['hit_pct'] for s in ['left','right']]
    result['hip_pitch_hit_pct']=[r['axes'][s+'_hip_pitch']['hit_pct'] for s in ['left','right']]
    z=np.load(D/(name+'.npz'))
    tau=z['torque'][:,[3,13]]*np.array([1,-1])
    angle=np.degrees(z['angles'][:,[3,13]]*np.array([1,-1]))
    t=np.interp(angle,data[:,0],torque)
    result.update(walk_assist_range_Nm=[float(t.min()),float(t.max())],opposing_ms_pct=(100*np.mean(tau>0,axis=0)).tolist(),
                  opposing_saturation_pct=(100*np.mean(tau>=.980665*ratio-1e-6,axis=0)).tolist())
    print('RESULT',name,result['seconds'],result['reason'],result['detail'],result['dx_m'],result['knee_hit_pct'],flush=True)
    return result
if __name__=='__main__':
    import multiprocessing as mp
    tests=[('stock',None,.023,1),('hardware',0.,.023,1),('assist',380.,.023,1),('soft',323.,.023,1),('stiff',437.,.023,1),
           ('mild',190.,.023,1),('medium',285.,.023,1),('light',95.,.023,1),('preload',350.,.020,1)]
    with mp.get_context('fork').Pool(4) as pool: result=pool.map(run,tests,chunksize=1)
    (D/'summary.json').write_text(json.dumps(result,indent=2)+'\n')
