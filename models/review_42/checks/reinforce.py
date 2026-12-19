from revise import *
import shutil
from itertools import product
cache=CHECKS/'thin'
cache.mkdir(exist_ok=True)
for name in ['left_yaw_roll','right_yaw_roll']:
    for ext in ['stl','json']:
        src=f'{name}.{ext}'
        if not (cache/src).is_file():shutil.copy2(REV/src,cache/src)
    old=tm.load_mesh(cache/f'{name}.stl')
    direction=1 if name.startswith('left') else -1
    # Gusset tapers at the two sides to leave space between the legs in yaw.
    x0=4.858948; z0=208.447952
    def gusset(start,cap):
        pts=[]
        for sign in [-1,1]:
            for z,w,y in [(174.,14.,6.85),(182.,14.,3.05),(191.,14.4,1.12),(211.,14.4,1.12),(216.2,13.,1.6),(217.8,11.5,2.60)]:
                for a,b in [(5.,y),(8.3,y+.80),(w,max(4.45,y+1.1)),(w,cap)]:
                    if z>=start and b<=cap: pts.append([x0+sign*a,b,z])
        return md.Manifold.hull_points(np.array(pts))
    band=gusset(170.,7.39)
    base=md.Manifold.hull_points(np.array([[x0+s*x,y,z] for s in [-1,1] for x,y,z in [(15.,13.,164.),(15.,14.,164.),(15.,14.,170.),(16.,11.,173.),(16.,9.5,172.),(16.,6.9,180.),(16.,7.38,181.),(7.,6.9,174.),(7.,5.0,181.),(7.,10.,171.)]]))
    add=band+(base-md.Manifold.cube((80.,60.,30.)).translate((-30.,7.39,173.2)))
    for p in frames[name]['ports'][0]['holes']:
        for rad,ymin,ymax in [(1.76,0.,8.),(3.33,0.,4.02)]:
            add=add-md.Manifold.cylinder(ymax-ymin,rad,quality=64).rotate((-90,0,0)).translate((p[0],ymin,p[2]))
    if direction==-1:add=add.mirror([0,1,0])
    part=max((body(old)+add).decompose(),key=lambda b:b.volume())
    side=name.split('_')[0]
    k=side+'_hip_yaw'
    lo,hi=limits[k]['joint_range_deg']
    tool=sweep(mesh(part),['trunk'],k,[-hi,-lo],.88,.285)
    part=max((part-tool).decompose(),key=lambda x:x.volume())
    for tol in [.002,.008,.012,.02,.033]:
        p=max(mesh(part.simplify(tol)).split(only_watertight=False),key=lambda b:b.volume)
        p.export(cache/'test.stl');q=tm.load_mesh(cache/'test.stl')
        print(tol,q.is_volume,q.body_count,[(round(d.volume,3),len(d.faces)) for d in q.split(only_watertight=False)][:15]);
        if q.is_volume and q.body_count==1:break
    assert q.is_volume and q.body_count==1
    data=json.loads((cache/(name+'.json')).read_text())
    data['sweeps'].append([['trunk'],k,[-hi,-lo],.88,.285])
    data.update(pre_rib_mm3=old.volume,new_volume_mm3=q.volume,reduction_percent=100*(1-q.volume/data['stock_volume_mm3']))
    mat=np.array(rotations[name]['local_to_print'])
    pr=q.copy().apply_transform(mat)
    delta=-pr.bounds[0];pr.apply_translation(delta);mat[:3,3]+=delta
    data['local_to_print']=mat.tolist()
    pr.export(REV/'print'/f'{name}.stl')
    cut=tm.load_mesh(REV/'print'/f'{name}.stl')
    assert cut.is_volume and cut.body_count==1
    shutil.copy2(cache/'test.stl',REV/f'{name}.stl')
    (REV/f'{name}.json').write_text(json.dumps(data,indent=2)+'\n')
    print(name,q.volume,old.volume,data['reduction_percent'])
(cache/'test.stl').unlink()
