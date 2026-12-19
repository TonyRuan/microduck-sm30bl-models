"""Paired jump replays with unmodified control streams, excluding the recomputed feedforward bias."""
from verify import *
import csv,hashlib
from concurrent.futures import ProcessPoolExecutor
choices={'biped':{120:'low',240:'v240',360:'strong'},'quad':{120:'120',240:'240',360:'interp360'}}
profiles={'biped':['original','mixed','grid15','struct35','lines100'],'quad':['original','mix_grid35','base_baseline','lean_grid15','stress_baseline']}
def source(k,rate):
    return D/(k+'_jump')/(choices[k][rate]+'.npz')
def calc(task):
    k,rate,profile,mass,options=task
    path=source(k,rate)
    with np.load(path) as f:ctrl=f['ctrl']
    r,h=replay(k,ctrl,profile,mass,**options)
    assert r["slew_deg_s"]<=rate+.01
    r.update(target_deg_s=rate,ctrl_source=str(path.relative_to(D)),sha256=hashlib.sha256(path.read_bytes()).hexdigest(),changes=options)
    if profile=='bounded' and mass=='original' and not options:
        np.savez_compressed(D/'data'/f'{k}_{rate}.npz',**h)
        save(D/'data'/f'{k}_{rate}.json',r)
        print(digest(r),flush=True)
    return r
def compare():
    tasks=[(k,rate,'bounded','original',{}) for rate in (240,120,360) for k in profiles]
    for k,weights in profiles.items():
        for rate in [120,240,360]:
            for p in ('ideal','smooth'):
                tasks.append((k,rate,p,'original',{}))
            for w in weights[1:]:
                tasks.append((k,rate,'bounded',w,{}))
            for opt in [{'strength':.9},{'strength':.8},{'dt':.0005},{'soft':.004},{'soft':.008}]:
                tasks.append((k,rate,'bounded','original',opt))
        for w in weights[1:]:
            tasks.append((k,240,'smooth',w,{}))
    with ProcessPoolExecutor(5) as pool: rows=list(pool.map(calc,tasks))
    save(D/'data'/'sweep.json',rows)
    with (D/'data'/'sweep.csv').open('w',encoding='utf-8-sig',newline='') as f:
        out=csv.writer(f)
        out.writerow('平台 目标变化率上限deg每秒 实际最大目标变化率deg每秒 驱动模拟 质量配置 kg 条件变化 腾空ms 最小脚底净空峰值mm 离地后重心上升mm 腾空顶点相对站立mm 离地速度m每秒 着地峰值N 最大姿态偏差度 最大关节超限度 最大实际速度rad每秒 末段稳定'.split())
        for r in rows:
            e=r['event'] or {}
            out.writerow([r['kind'],r['target_deg_s'],round(r['slew_deg_s'],4),r['model'],r['mass_profile'],round(r['kg'],5),str(r['changes']),
                *[round(e[key],5) if key in e else '' for key in ('air_ms','clear_mm','rise_mm','com_above_initial_mm','v0_m_s','land_peak_N')],
                *[round(r[k],4) for k in ('max_tilt_deg','limit_excess_deg','max_speed_rad_s')],int(r['settled'])])
if __name__=='__main__':compare()
