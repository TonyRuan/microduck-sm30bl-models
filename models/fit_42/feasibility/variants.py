"""Counterfactual mass and control sensitivity. Does not modify the installed model or its results."""
from pathlib import Path
import sys,json,tempfile,hashlib,os
import numpy as np
import mujoco as mj
D=Path(__file__).resolve().parent
T=D.parent/'training'
sys.path.insert(0,str(T))
import calibrate
from control.rl.ppo import PPO,torch,episode,MicroDuckWalkEnv,digest
from verify_walk import replay
def get(p):return json.loads(p.read_text())
table=get(T/'model/mass_table.json')
params=get(T/'model/parameters.json')
original=get(T/'learning/parameters.json')
shell=['head_L','head_R','face','eye_ring','camera_blank','lamp_blank','lower_bill']
def remove(names,grams):
    rows={r['key']:r['mass_g'] for r in table if r['key'] in names}
    return {k:v*(1-grams/sum(rows.values())) for k,v in rows.items()}
model=T/'runs/pilot/policy.zip'
if __name__=='__main__':
    torch.set_num_threads(1)
    cases={
      'nominal':({},{}),
      'recalibrated':({'cargo':250},{}),
      'head50':(remove(shell,50),{}),
      'head100':(remove(shell,100),{}),
      'rear50':({'cargo':200},{}),
      'even100':({**remove(shell,50),'cargo':200},{}),
      'printed10':({r['key']:r['mass_g']*.9 for r in table if r['sliced']},{}),
      'hip1':({},{7:-1,16:0,15:1}),
      'hip2':({},{7:-2,15:2}),
      'knee2':({},{11:-2,15:-2}),
      'hipknee1':({},{7:-1,11:-1}),
      'hipknee2':({},{7:-2,11:-2}),
    }
    actor=PPO.load(model,device='cpu')
    with tempfile.TemporaryDirectory() as tmp:
        for tag in sys.argv[1:] or cases:
            changes,bias=cases[tag]
            here=Path(tmp)/tag;here.mkdir()
            scene=T/'model/scene.xml'
            if changes:
                calibrate.generate(here/'model',changes);scene=here/'model/scene.xml'
            target=get(T/'learning/parameters.json')
            for k,v in bias.items():target['parameters'][k]+=v
            f=here/'params.json';f.write_text(json.dumps(target))
            env=MicroDuckWalkEnv(scene=scene,parameters=f,seconds=20,randomize=False)
            m=env.model;j=m.actuator_trnid[:,0];u=m.key_ctrl[env.key];q=m.key_qpos[env.key,m.jnt_qposadr[j]]
            preload=m.actuator_gainprm[:,0]*(u-q)
            r,c=episode(env,lambda obs,rng:actor.predict(obs,deterministic=True)[0],81)
            env.close()
            r.pop('example_footfalls',None)
            np.savez_compressed(here/'ctrl.npz',ctrl=c,dt=.02,initial_horizontal_velocity_m_s=[0.,0.])
            v=replay(scene,here/'ctrl.npz',here/'replay',0)
            with np.load(here/'replay.npz') as a:
                torque=a['torque_Nm']
                share=(np.abs(torque)>=.980665-1.e-6).mean(axis=0)*100
                rms=np.sqrt((torque**2).mean(axis=0))
                box=get(T/'model/walk_limits_deg.json')
                angles=np.degrees(a['qpos'][:,7:]);L=np.array([box[k] for k in params['joint_order']])
                exceed=np.any((angles<L[:,0])|(angles>L[:,1]),axis=1)
                peak_deg=np.array([a['tilt_deg'].max(),np.abs(a['heading_deg']).max()])
            doc=dict(scenario=tag,policy_sha256=digest(model),robot_sha256=digest(scene.parent/'robot.xml'),changes_g=changes,bias={original['parameter_names'][i]:v for i,v in bias.items()},kg=float(m.body_mass.sum()),hold_Nm=preload.tolist(),result=r,order=params['joint_order'],cap_percent=share.tolist(),rms_Nm=rms.tolist(),knees_percent=share[[3,13]].tolist(),knees_rms=rms[[3,13]].tolist(),beyond_walk_frames=int(exceed.sum()),peak_tilt_yaw=peak_deg.tolist(),forward=v['forward_counts'],switches=v['alternating_forward_transitions'])
            (D/'cases').mkdir(exist_ok=True);(D/'cases'/(tag+'.json')).write_text(json.dumps(doc,indent=2)+'\n')
            print(tag,round(doc['kg'],3),r['reason'],r['termination_detail'],r['seconds'],np.round(r['displacement_m'][:2],3),np.round(doc['knees_percent'],1),np.round(doc['knees_rms'],3),doc['forward'],doc['switches'],int(exceed.sum()),flush=True)
