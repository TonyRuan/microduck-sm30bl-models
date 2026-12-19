"""Counterfactual rigid head shift. All generated files stay below drive/."""
from pathlib import Path
import json,sys,shutil,tempfile
import xml.etree.ElementTree as ET
import numpy as np
HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(HERE.parent))
from variants import T,get,calibrate,PPO,torch,MicroDuckWalkEnv,model,digest,episode,replay,mj
SHIFT=np.array([-10.,0.,-5.])
HEAD=('head_pitch','head_yaw','head_roll','mouth')
def write(path,val):
    path.write_text(json.dumps(val,indent=2,ensure_ascii=False)+'\n')
def patch(src):
    rows=get(src/'mass_table.json');cfg=get(src/'parameters.json');xml=ET.parse(src/'robot.xml')
    factors={'head':[],'pitch_fixed':[],'plates':[]}
    for r in rows:
        key=None
        if r['body'] in [n+'_link' for n in HEAD]:key='head'
        if r['body']=='neck_pitch_link' and r['name'].startswith('head_pitch__'):key='pitch_fixed'
        if r['name'] in ('neck_front','neck_rear'):key='plates'
        if key:
            w=.5 if key=='plates' else 1.
            factors[key].append((r['name'],r['mass_g']))
            r['com_cad_mm']=(np.array(r['com_cad_mm'])+w*SHIFT).tolist()
    for n in HEAD:
        j=cfg['joints'][n]
        j['anchor_CAD_mm']=(np.array(j['anchor_CAD_mm'])+SHIFT).tolist()
    neck=xml.find('.//body[@name="neck_pitch_link"]')
    for node in neck:
        name=node.get('name','')
        w=1. if name in ('head_pitch_link','case_head_pitch') or name.startswith('vis_head_pitch__') else .5 if name in ('vis_neck_front','vis_neck_rear','col_neck_front','col_neck_rear') else 0.
        if w:
            pos=np.fromstring(node.get('pos','0 0 0'),sep=' ')
            node.set('pos',calibrate.fmt(pos+SHIFT*.001*w))
    xml.write(src/'robot.xml',encoding='utf-8',xml_declaration=True)
    write(src/'mass_table.json',rows);write(src/'parameters.json',cfg)
    return {k:sum(g for n,g in pairs) for k,pairs in factors.items()}
def generate(here,moved):
    orig=calibrate.SRC;mass={}
    try:
        if moved:
            tmp=here/'src';shutil.copytree(orig,tmp);mass=patch(tmp);calibrate.SRC=tmp
        calibrate.generate(here/'model',{'cargo':250})
    finally:calibrate.SRC=orig
    return here/'model/scene.xml',mass
def evaluate(here,moved,actor):
    tag='head_xm10_zm5' if moved else 'recalibrated'
    scene,parts=generate(here,moved)
    env=MicroDuckWalkEnv(scene=scene,seconds=20.,randomize=False,cad_guard=False)
    m=env.model;names=[m.actuator(k).name for k in range(15)];ji=m.actuator_trnid[:,0]
    q=m.key_qpos[env.key,m.jnt_qposadr[ji]];u=m.key_ctrl[env.key];kp=m.actuator_gainprm[:,0];kv=-m.actuator_biasprm[:,2]
    preload=(u-q)*kp;cap=m.actuator_forcerange[:,1]
    d=mj.MjData(m);mj.mj_resetDataKeyframe(m,d,env.key);mj.mj_forward(m,d)
    pos=(d.xpos[m.body('head_pitch_link').id]*1000).tolist()
    r,c=episode(env,lambda obs,rng:actor.predict(obs,deterministic=True)[0],81)
    env.close();r.pop('example_footfalls',None)
    print('episode',tag,r['reason'],r['termination_detail'],r['seconds'],r['displacement_m'],flush=True)
    np.savez_compressed(here/'ctrl.npz',ctrl=c,dt=.02,initial_horizontal_velocity_m_s=[0.,0.])
    v=replay(scene,here/'ctrl.npz',here/'replay',0)
    with np.load(here/'replay.npz') as a:
        u=np.repeat(c,20,axis=0)
        raw=kp*(u-a['qpos'][:-1,7:])-kv*a['qvel'][:-1,6:]
        before=np.clip(raw,-cap,cap)
        hist=dict(torque_Nm=a['torque_Nm'],t=a['t'],com=a['com'],loads=a['loads'],qpos=a['qpos'],heading_deg=a['heading_deg'],tilt_deg=a['tilt_deg'],before=before,raw=raw)
    assert np.allclose(np.array(r['displacement_m']),hist['com'][-1]-hist['com'][0],atol=1e-7)
    data=dict(scenario=tag,shift_CAD_mm=SHIFT.tolist() if moved else [0]*3,mass_groups_g=parts,
              robot_sha256=digest(scene.parent/'robot.xml'),policy_sha256=digest(model),kg=v['mass_kg'],order=names,
              hold_Nm=preload.tolist(),standing_COM_world_mm=(1000*hist['com'][0]).tolist(),head_pitch_world_mm=pos,
              result=r,velocity_m_s=v['mean_forward_m_s'],forward=v['forward_counts'],switches=v['alternating_forward_transitions'],
              slip_mm_s=v['mean_loaded_contact_point_slip_mm_s'],first_fall_s=v['first_fall_s'],flight_events=v['counts'])
    return data,hist
def metrics(hist,n):
    torque=hist['torque_Nm'][:n+1];before=hist['before'][:n];raw=hist['raw'][:n]
    angle=np.degrees(hist['qpos'][:n+1,7:]);box=get(T/'model/walk_limits_deg.json');order=get(T/'model/parameters.json')['joint_order']
    L=np.array([box[k] for k in order]);exceed=np.any((angle<L[:,0])|(angle>L[:,1]),axis=1)
    share=(np.abs(torque)>=.980665-1e-6).mean(axis=0)*100
    rms=np.sqrt((torque**2).mean(axis=0))
    return dict(seconds=.001*n,cap_percent=share.tolist(),rms_Nm=rms.tolist(),knees_percent=share[[3,13]].tolist(),
       knees_rms=rms[[3,13]].tolist(),knees_integrated_percent=100*(np.abs(before[:,[3,13]])>=.980665-1e-6).mean(axis=0),
       knees_raw_peak=np.max(abs(raw[:,[3,13]]),axis=0).tolist(),peak_tilt_yaw=[float(hist['tilt_deg'][:n+1].max()),float(np.abs(hist['heading_deg'][:n+1]).max())],
       displacement_m=(hist['com'][n]-hist['com'][0]).tolist(),beyond_walk_frames=int(exceed.sum()))
if __name__=='__main__':
    torch.set_num_threads(1);actor=PPO.load(model,device='cpu');samples=[]
    with tempfile.TemporaryDirectory(dir=HERE) as tmp:
        for moved in (False,True):
            here=Path(tmp)/str(int(moved));here.mkdir()
            data,h=evaluate(here,moved,actor);samples.append((data,h))
            data.update(metrics(h,len(h['t'])-1));data['knees_integrated_percent']=data['knees_integrated_percent'].tolist()
            print(data['scenario'],data['standing_COM_world_mm'],np.array(data['hold_Nm'])[[3,5,13]],data['knees_percent'],data['knees_rms'],data['peak_tilt_yaw'],data['forward'],data['switches'],flush=True)
    ref=get(HERE.parent/'cases/recalibrated.json')
    first=samples[0][0]
    assert first['robot_sha256']==ref['robot_sha256'] and np.allclose(first['cap_percent'],ref['cap_percent'])
    assert abs(first['kg']-samples[1][0]['kg'])<1e-9
    n=min(len(h['t'])-1 for data,h in samples)
    for data,h in samples:
        data['common_prefix']=metrics(h,n);data['common_prefix']['knees_integrated_percent']=data['common_prefix']['knees_integrated_percent'].tolist()
    write(HERE/'head_shift.json',[data for data,h in samples])
