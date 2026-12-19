"""Re-slice 15-axis MicroDuck variants from fit_42. Only statistics leave CuraEngine."""
from pathlib import Path
from concurrent.futures import ThreadPoolExecutor
import json, hashlib, subprocess, csv, math, sys
from collections import Counter

D=Path(__file__).resolve().parent
ROOT=D.parents[1]
P=ROOT/'fit_42/print'
ARCHIVE=ROOT/'platform_compare/jump_review/slice'
load=lambda f:json.loads(f.read_text())
digest=lambda f:hashlib.sha256(f.read_bytes()).hexdigest()
def save(f,obj):
    p=f.with_suffix('.pending')
    p.write_text(json.dumps(obj,indent=2,ensure_ascii=False,allow_nan=False)+'\n')
    p.replace(f)
table=load(ROOT/'fit_42/training/model/mass_table.json')
counts=Counter(x['key'] for x in table if x['sliced'])
bom=list(csv.reader((P/'整机BOM.csv').open(encoding='utf-8-sig')))
assert {x[1]:int(x[4]) for x in bom if x[2].startswith('STL/')}==counts
base=load(P/'unit_mass_g.json')
assert len(counts)==30 and sum(counts.values())==86 and counts.keys()==base.keys()
assert all(abs(x['mass_g']-base[x['key']])<1e-9 for x in table if x['sliced'])
mesh={r['name']:r for r in load(P/'audit/mesh.json') if r['name'] in counts}
category={k:Path(x['file']).parent.name for k,x in mesh.items()}
orig={}
for f in (P/'audit').glob('*_slices.json'):
    v=load(f)
    for r in v['parts']:
        if r['name'] in counts:
            assert r['name'] not in orig
            orig[r['name']]=dict(**r,settings=v['settings'])
assert orig.keys()==counts.keys()
for k in counts:
    assert digest(P/mesh[k]['file'])==orig[k]['sha256']==mesh[k]['sha256']
    assert abs(orig[k]['mass']-base[k])<.000051
feet={'left_foot','right_foot'}
shell={'head_L','head_R','eye_ring','camera_blank','lamp_blank','face'}
neck={'neck_rear','neck_front','head_pitch_yaw','head_yaw_roll','head_carrier'}
assert all(category[k]=='skin' for k in feet|shell)
def modes(s,k):
    if s=='baseline' or k in feet:return 'original'
    if s=='zoned' and k in shell:return 'shell12'
    if category[k]=='skin':return 'grid15'
    return 'grid35'
profiles=['baseline','mixed','zoned']
def run(engine,defs,force=False):
    versions={str(p.name if p.name.endswith('.js') else p.relative_to(defs)):digest(p) for p in [engine/'CuraEngine.js',*defs.glob('*/*.def.json')]}
    expected=load(D/'provenance.json')['definitions'] if (D/'provenance.json').exists() else load(ARCHIVE/'provenance.json')
    assert versions==expected
    folder=D/'stats'; folder.mkdir(exist_ok=True)
    def one(job):
        k,mode=job
        out=folder/f'{mode}_{k}.json'
        cached=ARCHIVE/'stats'/out.name
        if not force and cached.is_file() and load(cached)['sha256']==mesh[k]['sha256'] and load(ARCHIVE/'provenance.json')==versions:
            r=load(cached); source='reused'
        else:
            q=subprocess.run(['node',str(D/'slice.mjs'),str(engine),str(defs),category[k],k,mode],text=True,capture_output=True)
            if q.returncode:raise RuntimeError((job,q.stderr[-520:]))
            r=json.loads(q.stdout); source='resliced'
        assert r['profile']==mode and r['name']==k and r['mass']>0 and r['sha256']==mesh[k]['sha256']
        save(out,r)
        print(source,out.name,round(r['mass'],3),flush=True)
        return (out.name,source)
    jobs=list(dict.fromkeys((k,modes(s,k)) for s in profiles for k in counts if modes(s,k)!='original'))
    with ThreadPoolExecutor(3) as pool:
        record=dict(pool.map(one,jobs))
    save(D/'provenance.json',dict(definitions=versions,runner=digest(D/'slice.mjs'),inputs=record))
def bucket(k):
    if category[k]=='joint':return '通用关节'
    if k in feet:return '脚掌'
    if k in neck:return '头颈内架'
    if k=='trunk':return '腰梁'
    if k.endswith('_yaw_roll') or k.endswith('_roll_pitch'):return '髋桥'
    if category[k] in {'thigh','frame'}:return '大腿与小腿'
    if k in {'body_L','body_R'}:return '躯壳'
    if k=='lower_bill':return '下喙'
    if k=='rear_tray':return '后托'
    if k in shell:return '头壳与前脸'
    raise ValueError(k)
def report():
    prov=load(D/'provenance.json')
    assert prov['runner']==digest(D/'slice.mjs')
    fixed=sum(r['mass_g'] for r in table if not r['sliced'])
    groups=list(dict.fromkeys(map(bucket,base)))
    values={};fill={};support={};adhesion={}
    for s in profiles:
        values[s]={};fill[s]={};support[s]={};adhesion[s]={}
        for k,count in counts.items():
            mode=modes(s,k)
            if mode=='original':r=orig[k]
            else:
                assert f'{mode}_{k}.json' in prov['inputs']
                r=load(D/'stats'/f'{mode}_{k}.json')
                assert r['profile']==mode
            assert r['sha256']==mesh[k]['sha256']
            assert r['layers']==orig[k]['layers'] and r['layers']>0
            assert min(r['bounds_xy'][0])>=0 and max(r['bounds_xy'][1])<=220 and r['layers']*.2<=250
            a=r['settings']
            assert a['top_layers']==a['bottom_layers']==(3 if mode=='shell12' else 4)
            assert a['wall_line_count']==(2 if mode=='shell12' else 4 if category[k]=='skin' else 5)
            if mode!='original':
                assert a['infill_pattern']=='grid' and abs(80/a['infill_line_distance']-a['infill_sparse_density'])<1e-5
                assert a['infill_sparse_density']==int(mode[-2:])
            scale=math.pi*(a['material_diameter']/2)**2*.00127
            by_type={t:v*scale for t,v in r['lengths'].items()}
            net=sum(v for t,v in by_type.items() if t in {'WALL-INNER','WALL-OUTER','FILL','SKIN','GAP-FILL','IRONING'})
            assert abs(net-r['mass'])<1.e-7
            values[s][k]=base[k] if mode=='original' else net
            fill[s][k]=by_type.get('FILL',0.)
            support[s][k]=sum(v for t,v in by_type.items() if 'SUPPORT' in t)
            adhesion[s][k]=by_type.get('SKIRT',0.)
            assert abs(net+support[s][k]+adhesion[s][k]-sum(by_type.values()))<1.e-7
    total=lambda x:sum(counts[k]*g for k,g in x.items())
    printed=total(base)
    rows={}
    for s in profiles:
        weight=total(values[s])
        rows[s]=dict(robot_g=weight+fixed,printed_g=weight,change_saved_g=printed-weight,net_infill_g=total(fill[s]),
            net_other_g=weight-total(fill[s]),support_removed_g=total(support[s]),skirt_brim_removed_g=total(adhesion[s]),
            group_g={g:sum(counts[k]*values[s][k] for k in counts if bucket(k)==g) for g in groups})
    assert abs(printed+fixed-sum(r['mass_g'] for r in table))<1.e-8
    summary=dict(profiles=rows,qty=dict(counts),nonprint_g=fixed,solid_cad_g=total({k:mesh[k]['volume_mm3']*.00127 for k in counts}),
        origin_max_unit_error_g=max(abs(orig[k]['mass']-base[k]) for k in counts),origin=sum(counts[k]*orig[k]['mass'] for k in counts),
        quantities_by_group={g:sum(counts[k] for k in counts if bucket(k)==g) for g in groups},
        inputs=Counter(prov['inputs'].values()))
    save(D/'unit_mass_g.json',values)
    save(D/'summary.json',summary)
    with (D/'parts.csv').open('w',encoding='utf-8-sig',newline='') as f:
        w=csv.writer(f)
        w.writerow(['分类','零件名','数量','原单件g','减填充单件g','分区单件g','原单件内填充g','原单件墙和表皮等g','减填充装机减重g','分区装机减重g','减填充方案','分区方案','CAD实心单件g','原始文件','原单件支撑g不装机','原单件附着边g不装机'])
        for k in base:
            w.writerow([bucket(k),k,counts[k],*[round(values[s][k],5) for s in profiles],
                round(fill['baseline'][k],5),round(base[k]-fill['baseline'][k],5),
                *[round((base[k]-values[s][k])*counts[k],5) for s in profiles[1:]],
                *[modes(s,k) for s in profiles[1:]],round(mesh[k]['volume_mm3']*.00127,5),mesh[k]['file'],
                round(support['baseline'][k],5),round(adhesion['baseline'][k],5)])
    print(json.dumps(summary,indent=2,ensure_ascii=False))
if __name__=='__main__':
    if len(sys.argv)>1:
        import argparse
        p=argparse.ArgumentParser(description=__doc__)
        p.add_argument('engine',type=Path)
        p.add_argument('definitions',type=Path)
        p.add_argument('--no-cache',action='store_true',help='Slice all alternative part profiles, including the 16 shared with the 10-axis design')
        args=p.parse_args()
        run(args.engine.resolve(),args.definitions.resolve(),args.no_cache)
    report()
