from kit import *
import re
G=K/'guide';G.mkdir(exist_ok=True)
for file in ['module.md','hips.md','installation.png','step_17.png','step_18.png','step_31.png']:
    copy(ref/'guide'/file,G/file)
# Keep only meshes referred to by the two production XML files.
used={t.get('file') for label in ('simple','reference')for t in ET.parse(S/(label+'.xml')).findall('asset/mesh')}
for f in (S/'assets').glob('*.stl'):
    if f.relative_to(S).as_posix()not in used:f.unlink()
for tag in ('timing','period'):
    copy(D/'data'/('simple_'+tag+'.json'), E/('simple_'+tag+'.json'))
copy(W.parent/'path.json',E/'structure/path.json')
p=read(W.parent/'path.json')
with (G/'膝部侧向送钉.csv').open('w',encoding='utf-8-sig')as f:
    cw=csv.writer(f);cw.writerow(['步骤','孔号','离座高度 mm','退出方向 X','Y','Z','检查行程 mm','装入提示'])
    for k in ['14','23']:
        for j,a in p[k]['lateral'].items():cw.writerow([k,j,a['standoff_mm'],*[round(n,6)for n in a['outward_unit']],a['span_mm'],'从反方向侧送，再沿孔轴落座。仅查局部工具路径'])
# Expose the second period as a setting, for latency robustness checks.
p=S/'duck_env.py'
s=p.read_text().replace("duration=20.):","duration=20., period_s=.320):\n        if period_s not in (.320,.336): raise ValueError('Available test periods: 0.320 or 0.336 s')\n        self.period_s=period_s")
s=s.replace("r=TrimPolicy(m,D/('full_control.json'))","r=TrimPolicy(m,D/'full_control.json')\n        r.p[0]=self.period_s")
p.write_text(s)
p=S/'recheck.py'
s=(D/'recheck.py').read_text().replace('run(tag,ratio,lag):','run(tag,ratio,lag,period=.320):').replace('e=Duck(tag);','e=Duck(tag,period_s=period);')
s+="""
    for t in json.loads((D.parent/'evidence/simple_period.json').read_text()):
        if t['profile']!='t336':continue
        r,l=t['ratio'],t['lag']
        seconds,sat,dx=run('simple',r,l,.336)
        print('simple 336ms',r,l,round(seconds,2),round(sat,3),round(dx,4),flush=True)
        assert abs(seconds-t['seconds'])<1e-5 and abs(sat-t['sat'])<.001 and abs(dx-t['dx'])<.002
"""
p.write_text(s)
for f in (S/'assets').glob('*'):assert f.relative_to(S).as_posix()in used
print(len(used))
for n in ('simple','reference'):
 a=read(D/'data'/(n+'.json'));print(n,a['dx_m'],a['dy_m'],a['any_leg_hit_pct'],a['leg_pd_peak_Nm'],a['median_lift_mm'],a['min_forward_lift_mm'],a['loaded_slip_mm_s'],a['worst_leg_rms_Nm'],a['max_lateral_m'])
print('labels',[a['label']for a in read('data/validation.json')if a['ratio']==1 and not a['lag_ms']])
