"""Collect chosen geometry, mesh and slicing checks, and compare all trials."""
from pathlib import Path
import json,math,shutil,csv,hashlib
D=Path(__file__).resolve().parent
P=D/'study'
sel=['SD','F06']
load=lambda p:json.loads(p.read_text())
def compare(tag,h):
    if not (P/f'{tag}_{h}.json').exists():return {}
    ref=load(P/f'{tag[0]}0_{h}.json')['cases']
    now=load(P/f'{tag}_{h}.json')['cases']
    ratios={}
    for name in ('compliance_mm','body_p99_MPa','window_p99_MPa','window_peak_MPa'):
        if name not in next(iter(now.values())):continue
        z={k:100*(v[name]/ref[k][name]-1) for k,v in now.items()}
        worst=max(z,key=z.get)
        ratios[name]={'max_increase_pct':z[worst],'case':worst,'all_pct':z}
    return ratios
def slice_info(tag,mode):
    before=load(P/(tag[0]+'0')/(mode+'.json'))
    now=load(P/tag/(mode+'.json'))
    for v in ['settings','layers','name','supports_enabled']:assert before.get(v)==now.get(v)
    assert now['mass']>0 and now['layers']>0
    return dict(reference_g=before['mass'],proposed_g=now['mass'],saving_g=before['mass']-now['mass'],
                support_delta_g=now['support_g']-before['support_g'],layers=now['layers'])
def main():
    parts={};mass={}; table=[]
    for f in sorted(P.glob('*/audit.json')):
        a=load(f);tag=a['tag'];name=a['key']
        profiles={k:slice_info(tag,k) for k in ['grid35','original']}
        ratios={str(h):compare(tag,h) for h in [1.45,1.05,0.83]}
        part=dict(**a,slicing=profiles,increase=ratios)
        row=[tag,name,tag in sel,profiles['grid35']['proposed_g'],profiles['grid35']['saving_g'],profiles['original']['saving_g'],profiles['grid35']['support_delta_g']]
        for r in ratios.values():row.append(r.get('compliance_mm',{}).get('max_increase_pct',''))
        table.append(row)
        if tag not in sel:continue
        for sub,ext,src in [('cad','.step',f.parent),('cad','.stl',f.parent),('print','.stl',f.parent/'print')]:
            target=D/sub/(name+ext)
            target.parent.mkdir(exist_ok=True)
            shutil.copy2(src/(name+ext),target)
            if sub=='print':assert hashlib.sha256(target.read_bytes()).hexdigest()==load(f.parent/'grid35.json')['sha256']
        assert abs(a['spill_mm3'])<0.0001 and abs(a['spill_print_mm3'])<0.0001
        mass[name]=profiles['grid35']['proposed_g']
        parts[name]=part
        print(tag,profiles)
        for h,v in ratios.items():print(h,[(k,round(d['max_increase_pct'],2),d['case']) for k,d in v.items()])
    assert len(parts)==2
    (D/'selected.json').write_text(json.dumps(parts,indent=2)+'\n')
    (D/'mass.json').write_text(json.dumps(mass,indent=2)+'\n')
    with (D/'comparison.csv').open('w') as out:
        w=csv.writer(out);w.writerow(['tag','part','selected','grid35_g','grid35_saved_g','legacy_saved_g','support_delta_g','max_compliance_pct_h1.45','max_compliance_pct_h1.05','max_compliance_pct_h0.83']);w.writerows(table)
    for mode in ('grid35','original'):
        print(mode,15*sum(v['slicing'][mode]['saving_g'] for v in parts.values()))
if __name__=='__main__':main()
