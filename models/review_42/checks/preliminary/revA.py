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
            for z,w,y in [(164.,17.,12.),(170.,18.,6.5),(178.,19.,2.35),(212.,19.,2.35),(217.8,12.,2.9)]:
                for a,b in [(min(7.25,w),y),(w,min(y+4.65,cap)),(w,cap)]:
                    if z>=start and b<=cap: pts.append([x0+sign*a,b,z])
        return md.Manifold.hull_points(np.array(pts))
    band=gusset(170.,7.39)
    base=md.Manifold.hull_points(np.array([[x0+s*x,y,z] for s in [-1,1] for x,y,z in [(15.,13.,164.),(15.,14.,164.),(15.,14.,170.),(16.,11.,173.),(17.,6.6,173.),(17.,6.6,181.),(17.,7.38,181.),(7.,2.35,178.),(7.,2.35,181.),(7.,5.,169.)]]))
    add=band+(base-md.Manifold.cube((80.,60.,30.)).translate((-30.,7.39,173.2)))
    for p in frames[name]['ports'][0]['holes']:
        for rad,ymin,ymax in [(1.76,0.,8.),(3.33,0.,4.02)]:
            add=add-md.Manifold.cylinder(ymax-ymin,rad,quality=64).rotate((-90,0,0)).translate((p[0],ymin,p[2]))
    if direction==-1:add=add.mirror([0,1,0])
    part=max((body(old)+add).decompose(),key=lambda b:b.volume())
    for tol in [.002,.008,.012,.02,.033]:
        p=max(mesh(part.simplify(tol)).split(only_watertight=False),key=lambda b:b.volume)
        p.export(cache/'test.stl');q=tm.load_mesh(cache/'test.stl')
        print(tol,q.is_volume,q.body_count,[(round(d.volume,3),len(d.faces)) for d in q.split(only_watertight=False)][:15]);
        if q.is_volume and q.body_count==1:break
    assert q.is_volume and q.body_count==1
    data=json.loads((cache/(name+'.json')).read_text())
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
