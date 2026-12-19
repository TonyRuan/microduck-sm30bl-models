"""Re-register original neck mounting bores and adjacent seats after CAD extraction."""
from report import *
from extract import asstl,clean
k='trunk';o=solid(orig(k));T=align(k)
for tag in [90,94]:
    path=D/'trials'/f'trunk_{tag}'
    b=solid(tm.load(path/'cad.stl'));info=read(path/'spec.json')
    # The region above the top of the neck-end window was never part of the
    # design domain. Register the native shape here after float32 STL cleanup.
    for z in [186.17,187.21,185.76,188.23,186.98]:
        c=M.cube([29,35,14]).translate([39,-20,z]);s=b-(c-o)
        m=clean(mesh(max(s.decompose(),key=lambda u:u.volume())),T);u=asstl(m);v=asstl(m.copy().apply_transform(T))
        if not(u.is_volume and v.is_volume and u.body_count==v.body_count==1):continue
        d=solid(u)
        loss=max(abs((o^p).volume()-(d^p).volume())for p,q in hardware(k))
        access=max(abs((d^q).volume())for p,q in hardware(k))
        print(tag,z,u.volume,loss,access,flush=True)
        if loss>.001 or access>.001:continue
        dest=D/'trials'/f'trunk_{tag+6 if tag==90 else 98}';dest.mkdir(exist_ok=True)
        info.update(re_register_neck_above=z,volume=float(u.volume));(dest/'spec.json').write_text(json.dumps(info,indent=2))
        m.export(dest/'cad.stl');m.apply_transform(T).export(dest/'print.stl')
        break
