"""Independent matched comparisons on the MuJoCo plant.

Selection cases tune only the checkpoint index. The two test sets are kept
separate. A stopped run is always retained with its measured distance.
"""
from pathlib import Path
import argparse,hashlib,importlib.util,json,multiprocessing as mp,os,shutil
import numpy as np
from policy import D,S,DEG,Walk,SCALE
from plant import Plant,domain,mj

spec=importlib.util.spec_from_file_location('p3_walk_foot',S/'foot.py')
foot=importlib.util.module_from_spec(spec)
spec.loader.exec_module(foot)
N=2
VALID=range(31000,31012)
HELD=range(71000,71032)
HARD=range(91000,91012)

def save(p,x):
    p.parent.mkdir(parents=True,exist_ok=True)
    p.write_text(json.dumps(x,ensure_ascii=False,indent=2,allow_nan=False,default=lambda y:y.tolist())+'\n')

def init():
    global plant,measure
    plant=Plant()
    measure=Measurement(plant.m,plant.ground)

class Measurement:
    """Post-step state on an independent copy. No forces or controls are injected."""
    def __init__(self,m,ground):
        self.m=m;self.d=mj.MjData(m);self.ground=ground
        self.sites=[m.site(s+'_sole').id for s in foot.SIDES]
        self.foot={g:j for j,s in enumerate(foot.SIDES)for g in range(m.ngeom)
                   if m.geom(g).name.startswith(s+'_sole_') or m.geom(g).name==s+'_foot_shell'}
        self.vis=[foot.sole_vertices(m,s) for s in foot.SIDES]
        self.wrench=np.empty(6)
    def sample(self,data):
        m,d=self.m,self.d
        mj.mj_copyState(m,data,d,mj.mjtState.mjSTATE_INTEGRATION)
        mj.mj_forward(m,d)
        clear=np.array([d.geom_xpos[g,2]+(v@d.geom_xmat[g].reshape(3,3)[2]).min() for g,v in self.vis])
        loads=np.zeros(2);other=0.
        for i,c in enumerate(d.contact):
            a,b=c.geom
            if a!=self.ground and b!=self.ground:continue
            mj.mj_contactForce(m,d,i,self.wrench)
            j=self.foot.get(b if a==self.ground else a)
            if j is None:other+=max(0.,self.wrench[0])
            else:loads[j]+=max(0.,self.wrench[0])
        R=d.xmat[1].reshape(3,3)
        return (d.subtree_com[1].copy(),d.site_xpos[self.sites].copy(),clear,loads,
                np.arctan2(R[1,0],R[0,0]),R[:,2].copy(),other)

def evaluate(job):
    checkpoint,p,seconds,settle,trace,case=job
    e=plant;m=e.m;d=e.d
    e.reset(p)
    if settle:
        # Unassisted, with the stand key's fixed targets and no reset afterwards.
        for j in range(round(settle/.02)):
            if e.frame(d.ctrl.copy()):raise RuntimeError('Standing failed before takeover')
        e.t=0
    actor=Walk(m,zero=checkpoint=='zero',weights=None if checkpoint in ('zero','ppo') else D/'training'/f'actor_{checkpoint:03d}.npz')
    actor.reset(d)
    log=[measure.sample(d)];qpos=[d.qpos.copy()];controls=[];mods=[];max_step=0.
    T=int(round(seconds*50));torque,angles=np.empty((2,T*20,15))
    for j in range(T):
        cmd=actor.act(d)
        max_step=max(max_step,np.max(np.abs(cmd-d.ctrl))/DEG)
        assert cmd.shape==(15,) and np.isfinite(cmd).all() and max_step<=2.400001
        stopped=e.frame(cmd)
        controls.append(cmd);mods.append(actor.filtered*SCALE)
        s=slice(j*20,(j+1)*20);torque[s]=e.tau;angles[s]=e.q
        qpos.append(d.qpos.copy());log.append(measure.sample(d))
        if log[-1][6]>2:e.reason='nonfoot'
        if stopped or e.reason!='time':break
    assert not d.warning.number.any()
    torque=torque[:e.t*20];angles=angles[:e.t*20]
    com,sole,clear,loads,yaw,up,nonfoot=map(np.asarray,zip(*log))
    t=np.arange(j+2)*.02
    mods=np.asarray(mods)
    events=foot.swing_events(t,sole,clear,loads)
    fwd=[a for a in events if a['foot_swing_dx_mm']>1]
    seq=[a['side']for a in fwd];alternations=sum(a!=b for a,b in zip(seq,seq[1:]))
    dx,dy,_=com[-1]-com[0]
    target=max(.0,(seconds-1.6)*.06)
    completed=e.reason=='time'
    walking=completed and dx>=target and alternations>=(seconds-1.6)*3
    axisrms=np.sqrt(np.mean(torque**2,axis=0))
    sat=(abs(torque)>e.cap-1e-6).any(axis=1)
    result=dict(policy=checkpoint,case=case,seed=p['seed'],duration_s=seconds,settle_s=settle,
        mass_kg=m.body_mass.sum(),frames=e.t,seconds=t[-1],stop=e.reason,completed=completed,walking=walking,
        dx_m=dx,dy_m=dy,max_dy_m=max(abs(com[:,1]-com[0,1])),mean_abs_dy_m=abs(com[:,1]-com[0,1]).mean(),
        max_yaw_deg=max(abs(yaw))/DEG,max_tilt_deg=max(np.arccos(np.clip(up@up[0],-1.,1.)))/DEG,
        axis=e.names[axisrms.argmax()],rms_Nm=max(axisrms),peak_Nm=max(abs(torque).ravel()),
        sat_pct=100*sat.mean(),max_step_deg=max_step,trim_rms_deg=np.sqrt((mods**2).mean(axis=0)),
        trim_peak_deg=np.max(abs(mods),axis=0),forward=[seq.count(x)for x in foot.SIDES],alternations=alternations,
        median_lift_mm=np.median([z['fully_clear_mm']for z in fwd]) if fwd else 0.,
        other_N=max(nonfoot),lag_min_ms=min(e.delays[:e.t]),lag_max_ms=max(e.delays[:e.t]))
    if trace:
        td=D/'trajectories';td.mkdir(exist_ok=True)
        np.savez_compressed(td/f'{trace}.npz',t=t,qpos=qpos,ctrl=controls,com=com,sole=sole,
            clear=clear,loads=loads,yaw=yaw,tilt=np.arccos(np.clip(up@up[0],-1.,1.)),
            angles=angles,torque=torque,trim_deg=mods,lag_ms=e.delays[:e.t],actuators=e.names)
        save(td/f'{trace}.json',dict(result=result,domain=p,events=events))
    return result

def summary(x):
    done=[z for z in x if z['walking']]
    def avg(a,k):return float(np.mean([a1[k] for a1 in a])) if a else None
    return dict(n=len(x),completed=sum(z['completed'] for z in x),walking=len(done),mean_dx_all_m=avg(x,'dx_m'),
        mean_time_all_s=avg(x,'seconds'),mean_dx_walking_m=avg(done,'dx_m'),
        mean_path_error_walking_m=avg(done,'mean_abs_dy_m'),
        mean_abs_dy_walking_m=np.mean([abs(z['dy_m'])for z in done]) if done else None,
        mean_yaw_walking_deg=avg(done,'max_yaw_deg'),mean_rms_walking_Nm=avg(done,'rms_Nm'),
        mean_sat_walking_pct=avg(done,'sat_pct'))
def paired(rows):
    both=[a for a,b in zip(rows[0],rows[1])if a['walking'] and b['walking']]
    same=[b for a,b in zip(rows[0],rows[1])if a['walking'] and b['walking']]
    return dict(zero=summary(rows[0]),ppo=summary(rows[1]),matched_zero=summary(both),matched_ppo=summary(same),
        ppo_only=sum(b['walking'] and not a['walking'] for a,b in zip(*rows)),
        zero_only=sum(a['walking'] and not b['walking'] for a,b in zip(*rows)))

def loss(z):
    # Strong priority on survival, then on tracking. Penalize motion suppression and extra load.
    return (4.*(not z['walking'])+2.*(1.-z['seconds']/z['duration_s'])+
        13.*z['mean_abs_dy_m']+4.*abs(z['dy_m'])+.012*z['max_yaw_deg']+
        .024*min(z['sat_pct'],8)+.6*z['rms_Nm']+2*max(0,.08*(z['duration_s']-1.5)-z['dx_m']))

def choose(pool,checkpoints):
    configs=[domain(s) for s in VALID]
    configs.extend([domain(31020,nominal=True),domain(31021,nominal=True)|{'delay':5},
                    domain(31022,nominal=True)|{'delay':10}])
    rows=[]
    for k in ['zero']+checkpoints:
        data=pool.map(evaluate,[(k,p,60. if p['seed']==31020 else 10.,0.,None,'validation')for p in configs],chunksize=1)
        score=np.mean([loss(z) for z in data])+.30*loss(data[-3])
        eligible=all(z['walking']for z in data[-3:]) and data[-3]['sat_pct']<1.0
        rows.append(dict(checkpoint=k,score=score,eligible=eligible,summary=summary(data),runs=data))
        print(k,round(score,4),eligible,summary(data),flush=True)
        save(D/'validation.json',dict(configs=configs,rows=rows))
    best=min((t for t in rows[1:] if t['eligible']),key=lambda t:t['score'])
    k=best['checkpoint']
    src=D/'training'/f'actor_{k:03d}.npz'
    shutil.copy2(src,D/'weights.tmp')
    os.replace(D/'weights.tmp',D/'weights.npz')
    save(D/'selection.json',dict(checkpoint=k,score=best['score'],model_hash=foot.digest(S/'balance.xml'),
        control_hash=foot.digest(S/'feedback.py'),reference_hash=foot.digest(S/'tuned.json'),
        weight_hash=foot.digest(D/'weights.npz')))
    print('selected',k,flush=True)

def cases(pool,group,seeds,level,seconds):
    configs=[domain(s,level)for s in seeds]
    rows=[]
    for k in ('zero','ppo'):
        jobs=[(k,p,seconds,0.,None,group)for p in configs]
        xs=pool.map(evaluate,jobs,chunksize=1)
        rows.append(xs)
        save(D/f'{group}_{k}.json',dict(hash=foot.digest(D/'weights.npz'),configs=configs,runs=xs))
        print(group,k,summary(xs),flush=True)
    save(D/f'{group}.json',paired(rows))

def standards(pool):
    base=domain(45000,nominal=True)
    cases=[('nominal',base,60,0.),('takeover',base,20,1.5),
           ('fixed_5',base|{'delay':5},20,0.),('fixed_10',base|{'delay':10},20,0.),
           ('weak',base|{'level':1.,'torque':.85},20,0.),
           ('weak_lag',base|{'level':1.,'torque':.9,'delay':5},20,0.),
           ('jitter',base|{'delay':5,'jitter':5},20,0.)]
    jobs=[(k,p,n,h,('zero' if k=='zero' else name) if name=='nominal' else
            ('takeover' if k=='ppo' and name=='takeover' else None),name)
            for name,p,n,h in cases for k in ('zero','ppo')]
    rows=[]
    for z in pool.imap(evaluate,jobs):
        print(z['case'],z['policy'],z['stop'],*[round(z[q],4)for q in ('seconds','dx_m','dy_m','sat_pct','rms_Nm')],flush=True)
        rows.append(z)
        save(D/'standards.json',dict(hash=foot.digest(D/'weights.npz'),cases=cases,results=rows))

def main():
    ap=argparse.ArgumentParser()
    ap.add_argument('tasks',nargs='+',choices=['select','standards','held','hard'])
    ap.add_argument('--checkpoints',type=int,nargs='+',default=[10,20,35,50,65,80,95,110,125,140,155,170,180])
    args=ap.parse_args()
    with mp.get_context('spawn').Pool(N,initializer=init) as pool:
        for task in args.tasks:
            if task=='select':choose(pool,args.checkpoints)
            if task=='standards':standards(pool)
            if task=='held':cases(pool,'held',HELD,1.,20.)
            if task=='hard':cases(pool,'hard',HARD,1.45,12.)
if __name__=='__main__':main()
