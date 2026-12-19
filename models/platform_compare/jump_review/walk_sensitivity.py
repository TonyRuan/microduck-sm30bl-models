"""Verify whether the mass alternatives change the 20 s walking conclusion. No gait retuning."""
from verify import *
from compare_hops import profiles
from bench import World,run,TESTS
from concurrent.futures import ProcessPoolExecutor
import csv
def evaluate(x):
    k,name=x
    w=World(k)
    m=model(k,name)
    assert m.nu==w.model.nu and m.ngeom==w.model.ngeom
    assert [m.geom(i).name for i in range(m.ngeom)]==[w.model.geom(i).name for i in range(m.ngeom)]
    w.model=m;w.data=mj.MjData(m)
    w.u0=stance(m).copy()
    w.mass=m.body_mass.sum()
    r,_=run(w,TESTS['walk'])
    r['mass_profile']=name
    return r
if __name__=='__main__':
    with ProcessPoolExecutor(4) as pool: rows=list(pool.map(evaluate,[(k,n) for k,v in profiles.items() for n in v]))
    save(D/'data/walk.json',rows)
    with (D/'data/walk.csv').open('w',encoding='utf-8-sig',newline='') as f:
        a=csv.writer(f);a.writerow('结构 质量工况 估重kg 20秒前进m 横移m 最大单轴RMS扭矩Nm 最高单轴饱和率百分比 任务通过 超出步行区间采样数'.split())
        for r in rows:
            line=[r['kind'],r['mass_profile'],*[round(r[key],4) for key in ['mass_kg','along_m','cross_m','max_rms_Nm','max_limiting_pct']],int(r['pass_task']),r['outside_walk_samples']]
            print(*line);a.writerow(line)
