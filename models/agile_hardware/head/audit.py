from common import *
import hashlib,math
sha=lambda f:hashlib.sha256(f.read_bytes()).hexdigest()
audit={}
for k in ('head_L','head_R','lower_bill'):
    q=json.loads((D/'stats'/f'{k}_check.json').read_text())
    f=json.loads((D/'stats'/f'{k}.json').read_text())
    a,b=[D/p/f'{k}.stl' for p in ('cad','print')]
    assert f['name']==k and f['sha256']==sha(b)
    assert q['components']==[1,1] and q['cad_volume'] and q['print_volume']
    assert min(q['cut_to_protected_min_mm'])>1.8 and max(np.abs(q['protected_change_mm3']))<1e-4
    assert abs(q['excess_mm3'])<0.1
    m=tr.load_mesh(a)
    pr=tr.load_mesh(b)
    for mesh in (m,pr):
        assert mesh.is_volume and mesh.body_count==1
        assert len(solid(mesh).decompose())==1
    q.update(source_sha256=sha(A/'fit_42/revisions'/f'{k}.stl'),cad_sha256=sha(a),print_sha256=sha(b),
             source_name='fit_42/revisions/'+k+'.stl',net_g=f['mass'],raw_PETG_100pct_g=m.volume*0.00127,
             support_and_brim_g=sum(val for tag,val in f['lengths'].items() if 'SUPPORT' in tag or tag=='SKIRT')*math.pi*(1.75/2)**2*.00127,
             volume_removed_pct=100*(1-m.volume/q['base_mm3']),layers=f['layers'],bounds_xy=f['bounds_xy'],
             area_at_z_0p1_mm2=solid(pr).slice(.1).area())
    obj=solid(m)
    if k=='lower_bill': pts=[(x,y,327,337) for x in range(98,128) for y in range(-54,55) if abs(abs(y)-19)>1.5]
    else: pts=[(x,y*(1 if k=='head_L' else -1),342,351) for x in range(106,121) for y in range(8,38) if abs(y-23)>1.5]
    thick=[]
    for x,y,z,Z in pts:
        hits=obj.ray_cast((x,y,z),(x,y,Z))
        assert len(hits)>=2,(k,x,y,len(hits))
        thick.append(hits[1].position[2]-hits[0].position[2])
    q.update(deck_floor_probe_count=len(thick),deck_floor_vertical_sample_min_mm=min(thick))
    print(k,round(q['net_g'],3),round(q['support_and_brim_g'],3),q['area_at_z_0p1_mm2'],min(thick))
    audit[k]=q
(D/'validation.json').write_text(json.dumps(audit,indent=2)+'\n')
(D/'mass.json').write_text(json.dumps({k:q['net_g'] for k,q in audit.items()},indent=2)+'\n')
