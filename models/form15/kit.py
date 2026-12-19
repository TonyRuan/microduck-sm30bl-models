"""Collect the selected 15-axis FDM, evidence and portable MuJoCo assets."""
from base import *
import shutil,hashlib,csv,trimesh as tm
K=D/'Simple15';S=K/'simulation';P=K/'print';E=K/'evidence';W=D/'width/open/d4_x0'
ref=A/'kit'
sha=lambda p:hashlib.sha256(p.read_bytes()).hexdigest()
copy=shutil.copyfile
def package():
    for p in (S/'assets',P,E,K/'CAD',E/'structure',E/'head',K/'licenses'):p.mkdir(exist_ok=True,parents=True)
    shutil.copytree(ref/'licenses',K/'licenses',dirs_exist_ok=True)
    for fn in ['simple.png','simple.mp4','contact.png']:
        if (D/fn).exists():copy(D/fn,K/fn)
    for name in ('reference','simple'):
        p=D/'scene'/(name+'.xml')
        doc=ET.parse(p)
        for t in doc.findall('asset/mesh'):
            a=(p.parent/t.get('file')).resolve()
            file=Path('assets')/(sha(a)[:12]+'_'+a.name)
            copy(a,S/file);t.set('file',file.as_posix())
        dest=S/p.name;doc.write(dest,encoding='utf-8',xml_declaration=True)
        ma=mj.MjModel.from_xml_path(str(p));mb=mj.MjModel.from_xml_path(str(dest))
        for a in ['body_mass','body_pos','body_inertia','key_ctrl','key_qpos','mesh_vert','geom_pos','jnt_range','actuator_forcerange']:np.testing.assert_array_equal(getattr(ma,a),getattr(mb,a))
    for fn in ['limits.json','full_control.json','reference.py','requirements.txt']:copy(F/'portable'/fn,S/fn)
    env=(F/'portable/duck_env.py').read_text().replace("'rocker'","'simple'")
    a=env.index('        assert variant');b=env.index('        self.variant',a)
    env=env[:a]+"        assert variant in ('simple','reference')\n"+env[b:]
    (S/'duck_env.py').write_text(env)
    copy(D/'data/simple.npz',S/'simple.npz')
    copy(D/'recheck.py',S/'recheck.py')
    for name in ('simple','bridge','preload','B0','reference'):
        copy(D/'scene'/(name+'.json'),E/(name+'_geometry.json'))
        copy(D/'data'/(name+'.json'),E/(name+'_walk.json'))
    for pat in ('simple_*.json','validation.json','coarse.csv','fine.csv','first.json','four.json','tolerance.json','latency.json','boosted.json','motion.json','finalists.json','match.json'):
        for p in (D/'data').glob(pat):copy(p,E/p.name)
    for p in W.glob('*.json'):copy(p,E/'structure'/p.name)
    for fn in ('properties.json','lips.png'):copy(D/'chin'/fn,E/'head'/fn)
    for p in (D/'chin/stats').glob('*.json'):copy(p,E/'head'/p.name)
    copy(D/'width/summary.json',E/'shin_options.json')
    for path in W.parent.glob('*.json'):
        copy(path,E/'structure'/path.name)
    copy(D/'width/boost/path.json',E/'rejected_path.json')
    for path in ('validation.json','simple_fcl.json','simple_tip.json','simple_grip.json'):
        assert (E/path).exists()
    for name in ('first','four','tolerance','latency','boosted','finalists','match','shin_options'):
        p=E/(name+'.json')
        if p.exists():
            (E/'screening').mkdir(exist_ok=True)
            p.replace(E/'screening'/p.name)

    totals=[];sub={s+'_shin':W for s in side};sub.update({k:D/'chin' for k in ['head_L','head_R']})
    weights={p['name']:p['mass_g']for p in read(D/'chin/properties.json')['parts']};weights.update(read(W/'sliced.json'))
    with (ref/'打印件清单.csv').open(encoding='utf-8-sig') as f,(K/'打印件清单.csv').open('w',encoding='utf-8-sig')as t:
        r=csv.reader(f);w=csv.writer(t);head=next(r);w.writerow([*head[:2],*head[3:],'本轮改动'])
        for a in r:
            if int(a[1])<1:continue
            p=Path(a[0]);name=p.stem;new=name in sub
            src=sub[name]/'print'/p.name if new else ref/p
            if new:
                o=sub[name]/('cad' if name.startswith('head')else '')/p.name
                copy(o,K/'CAD'/p.name)
            else:assert sha(src)==a[9]
            tgt=P/p.name;copy(src,tgt);m=tm.load(tgt)
            if new:
                assert m.is_volume and m.body_count==1
                a[3]=format(weights[name],'.5f')
            a[8]=' × '.join(format(n,'.2f')for n in m.extents)
            a[0]=str(tgt.relative_to(K));a[9]=sha(tgt)
            w.writerow([*a[:2],*a[3:],'替换'if new else '沿用'])
            totals.append([int(a[1]),float(a[3]),m.is_volume,m.body_count,float(m.bounds[0,2]),name])
    assert sum(a[0]for a in totals)==83 and len(totals)==27
    print('parts',len(totals),sum(a[0]*a[1]for a in totals),[a for a in totals if not a[2] or a[3]!=1 or abs(a[4])>.01])
    save(E/'print_check.json',totals)
    with (ref/'五金清单.csv').open(encoding='utf-8-sig')as f,(K/'五金清单.csv').open('w',encoding='utf-8-sig')as t:
        w=csv.writer(t)
        for a in csv.reader(f):
            if a[2]!='0':w.writerow([a[0],a[1].replace('两版均','').replace('；','，'),a[2],a[4]])
    copy(ref/'装配顺序_full15.csv',K/'装配顺序参考.csv')
if __name__=='__main__':package()
