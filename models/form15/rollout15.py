from base import *
import multiprocessing as mp,tempfile
import walk_test
from assemble15 import build
def job(case):
    label,r,lag,time=case
    with tempfile.TemporaryDirectory() as temp:
        path=(D/'data' if r==1 and not lag and time==20 else Path(temp))/label
        z=walk_test.benchmark(D/'scene'/(label+'.xml'),time,r,lag,path)
        out=dict(label=label,**{k:z[k]for k in ['ratio','lag_ms','mass_kg','seconds','reason','detail','dx_m','dy_m','forward','alternations','min_forward_lift_mm','median_lift_mm','any_leg_hit_pct','leg_sum_square_Nm2','worst_leg_rms_Nm','leg_pd_peak_Nm','loaded_slip_mm_s','max_lateral_m','peak_tilt_deg','peak_yaw_deg']})
        for name in ['hip_roll','knee','ankle','hip_pitch']:out[name]=[z['axes'][s+'_'+name]['rms_Nm']for s in side]
        out['neck_rms']=z['axes']['neck_pitch']['rms_Nm']
        print(label,r,lag,z['seconds'],z['forward'],*[round(out[k],3)for k in ['dx_m','dy_m','any_leg_hit_pct','worst_leg_rms_Nm','neck_rms','leg_sum_square_Nm2','loaded_slip_mm_s']],flush=True)
        return out
def batch(cases,filename,workers=5):
    with mp.Pool(workers)as p:r=p.map(job,cases,chunksize=1)
    save(D/'data'/filename,r)
if __name__=='__main__':
    if sys.argv[1]=='screen':
        jobs={'stock':[0]*8,'ctrl':[0,0,0,10,-2,-1,-2,0],'slim':[6],'bend':[6,0,6],'rail':[6,0,0,0,0,0,0,1,1],'pre':[6,0,0,6],'bendpre':[6,0,6,6],'a':[6,0,0,10,-2,-1,-2],'b':[6,0,6,0,0,-1,0],'c':[6,0,0,10,0,-1,-2],'e':[6,0,0,6,-2],'f':[6,0,0,0,-2],'g':[6,0,0,6,-2,-1,-2],'t':[0,0,0,6,-2,0,0,0]}
        for name,args in jobs.items():build(name,*args)
        batch([(label,1,0,20) for label in jobs],'finalists.json')
    else:batch([(label,r,lag,20)for label in sys.argv[2:]for r,lag in [(1,0),(.85,0),(1,5),(1,10),(.9,5)]],sys.argv[1]+'.json')
