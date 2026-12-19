from model import *
import hashlib
from math import pi
def gets(p):return json.loads(p.read_text())
def hashf(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def check(side):
    a,b,c=design(side);sign=1 if side=='L' else -1
    source=A/f'fit_42/print/STL/skin/head_{side}.stl'
    pth=D/f'print_sources/STL/skin/head_{side}_trial.stl'
    m=tr.load_mesh(pth)
    q=np.array(gets(A/f'fit_42/revisions/head_{side}.json')['local_to_print'])
    reference=tr.load_mesh(source)
    assert m.is_volume and m.body_count==1 and len(m.split(only_watertight=False))==1
    assert m.euler_number==reference.euler_number and np.max(abs(m.bounds-reference.bounds))<.0003
    saved=solid(m.copy().apply_transform(np.linalg.inv(q)))
    excess=(saved-a).volume()
    assert abs((b-a).volume())<.001 and excess<.06
    p=layout['skin_ports']['head_b' if side=='L' else 'head_a']
    C,N,U,V=[np.array(p[k]) for k in ['center','normal','u','v']]
    keep=[box([-10,-10,-.1],[10,10,4.0]).transform(np.column_stack([U,V,N,C]))]
    keep+=[M.cylinder(22,5,5,32).transform(np.column_stack([U,V,N,pt-N])) for pt in p['holes']]
    for z in (124.5,139):
        pt=(np.array([81.25,sign*31,z])+layout['official_trunk_shift_before_scaling'])*layout['scale']
        keep.append(box(pt-[8,6,6],pt+[1,6,6]))
    gaps=[c.min_gap(f,30.) for f in keep]
    assert min(gaps)>.01
    summaries=[]
    for mode in range(2):
        changes=0; mins=[];hits=0
        for x in np.arange(-34,110,.45):
            for y in np.arange(5 if mode==0 else 377,70 if mode==0 else 423,.45):
                start=[x,sign*y,439] if mode==0 else [x,sign*90,y]
                end=[x,sign*y,360] if mode==0 else [x,0,y]
                U=a.ray_cast(start,end);V=b.ray_cast(start,end)
                if not U:continue
                hits+=1
                if not V or np.linalg.norm(np.subtract(U[0].position,V[0].position))>.01:changes+=1
                elif len(U)>1 and len(V)>1:
                    aft=np.linalg.norm(np.subtract(V[1].position,V[0].position));bef=np.linalg.norm(np.subtract(U[1].position,U[0].position))
                    if aft<bef-.025:mins.append(aft)
        summaries.append(dict(direction=['top','side'][mode],hits=hits,changed_surface=changes,thinned_chords=len(mins),min_chord_mm=min(mins)))
        assert not changes
    mass=gets(D.parent/'slice/unit_mass_g.json')
    result=dict(side=side,old_volume_mm3=a.volume(),trial_volume_mm3=m.volume,excess_mm3=(b-a).volume(),excess_after_stl_mm3=excess,
                old_sha256=hashf(source),trial_sha256=hashf(pth),bbox_mm=m.bounds.tolist(),volume_single_shell=True,euler=int(m.euler_number),cut_gap_to_pad_4screws_2front_mm=gaps,ray_test=summaries)
    for mode,key in [('baseline',''),('zoned','_zone')]:
        x=gets(D/f'{side}{key}.json')
        assert x['sha256']==hashf(pth)
        old=mass[mode]['head_'+side]
        extra=sum(x['lengths'].get(i,0.) for i in ['SUPPORT','SUPPORT-INTERFACE','SKIRT'])*pi*.875**2*1.27/1000.
        result[mode]=dict(reference_g=old,trial_g=x['mass'],saved_g=old-x['mass'],support_and_brim_g=extra)
    return result
if __name__=='__main__':
    print('Audit 0.45 mm sampling grid')
    checks=[check(s) for s in 'LR']
    (D/'audit.json').write_text(json.dumps(checks,indent=2)+'\n')
    for x in checks:print(x['side'],x['baseline'],x['zoned'],x['ray_test'],x['cut_gap_to_pad_4screws_2front_mm'])
