"""A small, separate walkability diagnostic, outside the frozen-policy comparison."""
from pathlib import Path
import os,sys,itertools,multiprocessing as mp
import forward as f
import numpy as np,json
D=Path(__file__).resolve().parent
OUT=D/'diagnostic'
SCENE=f.SCENES['pod']
REF=f.PARAMS
def adjust(p,proposal):
    period,gain,phase,lift,tilt,*extra=proposal
    a,b=p[2:4].copy()
    s,c=np.sin(np.radians(phase)),np.cos(np.radians(phase))
    p[0]=period
    p[2:4]=gain*np.array([a*c-b*s,a*s+b*c])
    p[[10,14]]*=lift
    p[7]+=tilt
    if extra:p[4],p[5]=extra[:2]
    return p
def trial(pair):
    proposal,seconds=pair
    e=f.Trial(SCENE,1.,0)
    adjust(e.ref.policy.p,proposal)
    e.period=proposal[0]
    log=[e.measure()]
    for i in range(round(seconds/e.dt)):
        reason,detail=e.step()
        log.append(e.measure())
        if reason: break
    _,_,com,sole,clear,load,slip,yaw,tilt,_=map(np.asarray,zip(*log))
    t=np.arange(len(log))*e.dt
    ev=f.swing_events(t,sole,clear,load)
    fwd=[v for v in ev if v['foot_swing_dx_mm']>1]
    sides=[v['side'] for v in fwd]
    alt=sum(i!=j for i,j in zip(sides,sides[1:]))
    dx=com[-1,0]-com[0,0]
    dy=np.max(abs(com[:,1]-com[0,1]))
    height=np.median([v['fully_clear_mm'] for v in fwd]) if fwd else 0.
    score=8*alt+130*dx-90*dy+3*height-14*max(abs(yaw))+3*t[-1]+(8 if not reason else 0)
    return dict(params=list(proposal),score=round(float(score),3),seconds=t[-1],reason=reason or 'time_limit',
                detail=detail,lr=[sides.count(s) for s in f.SIDES],alt=alt,dx=round(float(dx),4),
                lateral=round(float(dy),4),peak_yaw=round(float(np.degrees(max(abs(yaw)))),2),
                lift_mm=round(float(height),3),highest_mm=np.round(1000*clear.max(axis=0),2).tolist())
def grid(label,points,seconds=4):
    with mp.get_context('fork').Pool(6) as pool:
        results=list(pool.map(trial,[(p,seconds) for p in points],chunksize=1))
    results.sort(key=lambda x:-x['score'])
    f.save(OUT/(label+'.json'),dict(scene_sha256=f.sha(SCENE),baseline_sha256=f.sha(REF),seconds=seconds,
                  parameters=['period_seconds','roll_amplitude_factor','roll_phase_shift_degrees',
                  'lift_factor','hip_pitch_bias_delta_degrees','optional_roll_p','optional_roll_d'],trials=results))
    print(label,len(results),results[:5],flush=True)
    return results
if __name__=='__main__' and '--scan' in sys.argv:
    OUT.mkdir(exist_ok=True)
    grid('initial',itertools.product([.32,.36,.4,.44,.48,.56],[1.,1.4,1.8],[-25,0,25],[1.],[0.]))
    grid('sway',itertools.product([.36,.44,.52,.64],[1.2,1.8],[-90,-55,-25,10],[-.45,.35,.65],[0.]))
    grid('feedback',itertools.product([.32,.4],[1.,1.6],[-45,0,45],[1.],[0.],[-1.,0.,1.,2.],[-.08,0.,.10]))
    best=grid('roll_only',itertools.product([.32],[1.4,1.6,1.8,2.],[35,45,55],[1.],[0.],[.32953757321933985,1.,1.5,2.],[0.,.046022273138502164]),6.)
    check=grid('long',[r['params'] for r in best[:8]],20.)
if __name__=='__main__':
    # Smallest lateral drift among survivors with >= 50 steps/foot and no missing alternations.
    candidates=json.loads((OUT/'long.json').read_text())['trials']
    choice=min((r for r in candidates if r['seconds']==20 and r['reason']=='time_limit'
                and min(r['lr'])>=50 and r['alt']==sum(r['lr'])-1),key=lambda r:r['lateral'])
    params=json.loads(REF.read_text())
    before=np.array(params['parameters'])
    after=adjust(before.copy(),choice['params'])
    changed=[dict(i=int(i),name=params['parameter_names'][i],before=before[i],after=after[i])
             for i in np.flatnonzero(before!=after)]
    params.update(source='pod_only_diagnostic',search='small_grid',parent_sha256=f.sha(REF),
                  changed=changed,parameters=after.tolist(),period_s=after[0])
    f.PARAMS=OUT/'pod_diagnostic_parameters.json'
    f.save(f.PARAMS,params)
    r=f.benchmark(SCENE,20,1.,0,OUT/'pod')
    r['vs_standalone_15_channel_reference']=f.check_pod_projection(r,SCENE)
    r['diagnostic_only']=True
    r['changed']=changed
    f.save(OUT/'pod.json',r)
    print({k:v for k,v in r.items() if k not in ('events','axes')})
