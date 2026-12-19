"""Recompute the primary replays from source commands and verify trace timing, mechanics and stored outcomes."""
from verify import *
from compare_hops import choices,source
from collections import Counter
import hashlib,csv

def push_off(kind,h,a,start):
    """Integrate from the COM minimum to the first sample with all soles clear."""
    m=model(kind,'original')
    mass=m.body_mass.sum()
    dt=m.opt.timestep
    u=h['tau'][start:a]
    v=h['speed'][start:a]
    limited=np.abs(u)>=CAP-1e-6
    return dict(platform=kind, interval_ms=[int(start),int(a)], duration_ms=int(a-start),
                mean_support_in_body_weights=float(h['force'][start:a].mean()/(mass*-m.opt.gravity[2])),
                joint_data=[dict(name=m.actuator(i).name,
                                 abs_peak_torque_Nm=float(abs(u[:,i]).max()),
                                 at_rated_cap_ms=float(limited[:,i].sum()*dt*1e3),
                                 driving_at_rated_cap_ms=float((limited[:,i]&(u[:,i]*v[:,i]>0)).sum()*dt*1e3),
                                 peak_speed_rad_s=float(abs(v[:,i]).max()))
                            for i in range(m.nu)])

def main():
    results=[]; launch=[]
    for kind in ['biped','quad']:
        for rate in [120,240,360]:
            path=D/'data'/f'{kind}_{rate}'
            ctrl=source(kind,rate)
            saved=read(path.with_suffix('.json'))
            assert hashlib.sha256(ctrl.read_bytes()).hexdigest()==saved['sha256']
            r,h=replay(kind,np.load(ctrl)['ctrl'])
            with np.load(path.with_suffix('.npz')) as cached:
                for key in h:np.testing.assert_allclose(h[key],cached[key],rtol=1e-7,atol=1e-8)
            e=r['event'];a=round(e['start_ms']);b=a+round(e['air_ms'])
            assert h['force'][a:b].max()<1e-6 and h['clear'][a:b].min()>0
            assert r['settled'] and r['limit_excess_deg']<.0001 and r['max_nonfoot_ground_N']<.1
            # Independent check: centre of mass must move ballistically when completely unloaded.
            z=h['com'][a:b,2]
            ts=np.arange(len(z))*.001
            fit=np.polyfit(ts,z,2)
            err=np.max(abs(np.polyval(fit,ts)-z))
            z0=h['com'][:a,2].argmin()
            assert abs(fit[0]*2+9.80665)<.01 and err<1e-5
            if rate==240:
                launch.append(push_off(kind,h,a,z0))
                meta=read(D/'media'/'jump_240.json')['data'][kind]
                assert meta['takeoff_ms']==a and meta['touchdown_ms']==b
                for field in ('clearance','com_rise'):
                    assert abs(meta['peak_'+field+'_mm']-e['clear_mm' if field=='clearance' else 'rise_mm'])<1e-6
            impulse=np.sum((h['force'][z0:a]-r['kg']*9.80665)*.001)
            results.append(dict(platform=kind,slew_cap=rate,air_ms=b-a,accel_fit_m_s2=float(fit[0]*2),fit_max_error_mm=err*1.e3,
                predicted_rise_mm=1e3*e['v0_m_s']**2/(2*9.80665),rise_mm=e['rise_mm'],peak_20ms_support_in_bw=float(np.convolve(h['force'][:a],np.ones(20)/20,mode='valid').max()/(r['kg']*9.80665)),
                net_impulse_from_crouch_Ns=impulse,launch_momentum_Ns=e['v0_m_s']*r['kg']))
            print(kind,rate,'COM acceleration',round(fit[0]*2,3),'peak fit error mm',round(err*1000,6),'time ms',b-a)
    save(D/'data/ballistic.json',results)
    save(D/'data/push_off_240.json',launch)
    for kind,profiles in [('quad',['mix_grid35','lean_grid15','base_baseline','stress_baseline'])]:
        for key in profiles:
            ig=read(D/'slice/joint_g.json')
            k,a=key.split('_')
            dest=D/'mass'/(key+'.xml')
            m=variant.make(k,joint_g=ig[a],recalibrate=True,out=dest)
            check=mj.MjModel.from_xml_path(str(dest))
            for nm in ('body_mass','body_inertia','body_ipos','key_ctrl'):
                np.testing.assert_allclose(getattr(m,nm),getattr(check,nm))
    rows=read(D/'data/sweep.json')
    assert len(rows)==80 and len(read(D/'data/walk.json'))==10
    for r in rows:assert r['sha256']==hashlib.sha256((D/r['ctrl_source']).read_bytes()).hexdigest()
    assert len(list(csv.reader((D/'data/sweep.csv').open())))==81
    for x in ('low','v240','strong'):
        for row in read(D/'biped_jump'/(x+'_checked.json')):
            assert row['cad']['intersections']==0
    assert all(r['intersections']==0 for r in read(D/'data/quad_cad.json'))
if __name__=='__main__':main()
