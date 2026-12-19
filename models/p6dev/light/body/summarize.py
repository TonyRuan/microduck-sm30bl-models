"""Selection after frame, paired loading and projected line-of-sight screens."""
from pathlib import Path
import json
D=Path(__file__).resolve().parent
def read(name):return json.loads((D/name).read_text())
screen=read('battery_visibility.json')
tab={}
for style in ['open','guarded']:
    shell={side:read(f'{style}/body_{side}.stl.json') for side in ['L','R']}
    results={f'{side}_{dx}':read(f'{style}_{side}_{dx}.json')['relative_stiffness'] for side in ['L','R']for dx in [1.2,1.0]}
    minK=min(v for case in results.values()for v in case.values())
    vert=min(case['tray_2']for case in results.values())
    holes=sum(s['genus_change'] for s in shell.values())
    rays=[a for r in screen[style].values()for a in r]
    gain=sum(s['old_mm3']-s['new_mm3'] for s in shell.values())
    tab[style]=dict(new_windows=holes,cut_mm3=gain,minimum_single_load_relative_stiffness=minK,minimum_vertical_relative_stiffness=vert,normal_pack_ray_count=sum(r['n'] for r in rays),normal_clear_ray_count=sum(r['clear'] for r in rays),projected_unshielded_area_mm2=sum(r['unshielded_mm2']for r in rays),per_side=shell)
best=max([k for k,v in tab.items() if v['projected_unshielded_area_mm2']<1e-6 and v['minimum_single_load_relative_stiffness']>=.95],key=lambda k:tab[k]['cut_mm3'])
assert best=='guarded'
result=dict(selected=best,screening=tab)
(D/'screen.json').write_text(json.dumps(result,indent=2)+'\n')
print(best,tab[best]['minimum_single_load_relative_stiffness'])
