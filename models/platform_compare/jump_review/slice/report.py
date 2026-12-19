"""Reconcile measured G-code extrusion, mass-table counts and CAD volume."""
from pathlib import Path
import math,json,csv,collections
from derive import D, B, read, save, profile, n, baseline, shell, feet, table
def archived():
    """Use full CAD audit when available, or the embedded extract of it."""
    p=D.parents[2]/'fit_42/print/audit'
    if not (p/'mesh.json').exists():return read(D/'source.json')
    mesh={x['name']:x for x in read(p/'mesh.json') if x['name'] in n}
    out={}
    for f in p.glob('*_slices.json'):
        rec=read(f)
        for item in rec['parts']:
            k=item['name']
            if k not in n:continue
            assert mesh[k]['sha256']==item['sha256']
            out[k]=dict(file=mesh[k]['file'],volume_mm3=mesh[k]['volume_mm3'],settings=rec['settings'],**item)
    assert set(out)==set(n)
    save(D/'source.json',out)
    return out
def buckets(k):
    if n[k]==10:return '关节组件'
    if k in feet:return '承力脚掌'
    if k in shell:return '躯壳'
    if k=='rear_tray':return '后托'
    return '腰梁与腿架'
def summary():
    data=archived()
    modes=['baseline','grid15','grid35','mixed','struct35','lines100']
    rows={mode:profile(mode) for mode in modes}
    joints={mode:{k[:3]:v for k,v in rows[mode].items() if n[k]==10} for mode in ['grid35','grid15','lines100','baseline']}
    save(D/'joint_g.json',joints)
    fill={}
    for mode in ('baseline','grid15','grid35','lines100'):
        fill[mode]={}
        for k in n:
            rec=data[k] if mode=='baseline' else read(D/'stats'/f'{mode}_{k}.json')
            assert rec['sha256']==data[k]['sha256']
            net={part:v for part,v in rec['lengths'].items() if part in ('WALL-INNER','WALL-OUTER','FILL','SKIN','GAP-FILL','IRONING')}
            scale=math.pi*(rec['settings']['material_diameter']/2)**2*.00127
            assert abs(sum(net.values())*scale-rows[mode][k])<.0001
            fill[mode][k]=net.get('FILL',0.)*scale
    solid={k:data[k]['volume_mm3']*.00127 for k in n}
    base={'solid':solid,**rows}
    sums={'groups':{},'mass_g':{},'fill_g':{}}
    nonprint=sum(r['mass_g'] for r in table if not r['sliced'])
    for cls in dict.fromkeys(map(buckets,n)):
        sums['groups'][cls]={mode:sum(count*vals[k] for k,count in n.items() if buckets(k)==cls) for mode,vals in base.items()}
    for m,vals in base.items():
        total=sum(n[k]*vals[k] for k in n)
        sums['mass_g'][m]=dict(printed=total,robot=nonprint+total,fixed_nonprinted=nonprint)
    sums['fill_g']={mode:sum(n[k]*vals[k] for k in n) for mode,vals in fill.items()}
    sums['check_g']={k:read(D/'stats'/file)['mass']-baseline[k] for k,file in [('trunk','all175_trunk.json'),('F01_fixed_saddle','original_F01_fixed_saddle.json')]}
    save(D/'summary.json',sums)
    with (D/'parts.csv').open('w',encoding='utf-8-sig',newline='') as f:
        w=csv.writer(f);w.writerow(['分组','名称','装机数','CAD实心g','原切片g','网格15%g','网格35%g','混合g','只减结构填充g','直线100%g','原网格内部填充g','原墙与表皮g','混合方案装机减重g'])
        for k,count in n.items():
            w.writerow([buckets(k),k,count,*[round(vals[k],5) for vals in base.values()],round(fill['baseline'][k],5),round(baseline[k]-fill['baseline'][k],5),round((baseline[k]-rows['mixed'][k])*count,5)])
    print(json.dumps(sums,indent=2,ensure_ascii=False))
if __name__=='__main__':summary()
