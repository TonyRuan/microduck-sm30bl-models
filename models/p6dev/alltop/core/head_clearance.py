from locate import *
from extract import asstl,clean
k='trunk'
def fix():
    src=D/'trials/trunk_99';info=read(src/'spec.json')
    o=solid(orig(k));b=solid(tm.load(src/'cad.stl'));T=align(k)
    p=solid(hardware_mesh());n=np.array(ports(k)[-1]['normal']);h=np.array(ports(k)[-1]['holes'][1])
    r0=b^p
    dat=dict(fastener='neck_pitch/moving_port_heads',center=h,normal=n,stock_min_gap=o.min_gap(p,1.),initial_overlap_mm3=r0.volume(),initial_overlap_bbox=r0.bounding_box())
    a=mesh(r0).triangles[:,:,:2]
    dat['nominal_radial_depth_mm']=float(2.85-shp.distance(shp.polygons(a),shp.Point(h[:2])).min())
    for rr in (3.08,3.072,3.06,3.10,3.015):
        # repair one non-design wall of the screw head entry only.
        relief=pin(rr,h,n,3.53,6.35)
        c=b-relief
        m=clean(mesh(max(c.decompose(),key=lambda u:u.volume())),T)
        u=asstl(m);v=asstl(m.copy().apply_transform(T))
        if not(u.is_volume and v.is_volume and u.body_count==v.body_count==1):continue
        d=solid(u);e=solid(v.copy().apply_transform(np.linalg.inv(T)))
        land=max(abs((d^a).volume()-(o^a).volume())for a,f in hardware(k))
        access=max(abs((d^f).volume())for a,f in hardware(k))
        gap=min(d.min_gap(p,.1),e.min_gap(p,.1))
        print(rr,land,access,gap,b.volume()-d.volume(),flush=True)
        if gap<.007 or land>.001 or access>.001:continue
        dat.update(radius=rr,distance_interval=[3.53,6.35],final_overlap_mm3=(d^p).volume(),final_gap_CAD=d.min_gap(p,.1),final_gap_inverse_print=e.min_gap(p,.1),removed_mm3=b.volume()-d.volume())
        dest=D/'trials/trunk_97';dest.mkdir(exist_ok=True)
        info.update(neck_head_clearance=dat,volume=float(u.volume))
        (dest/'spec.json').write_text(json.dumps(info,indent=2,default=lambda q:q.tolist()))
        (D/'head_clearance.json').write_text(json.dumps(dat,indent=2,default=lambda q:q.tolist()))
        m.export(dest/'cad.stl');m.apply_transform(T).export(dest/'print.stl')
        return
    raise ValueError('no valid correction')
if __name__=='__main__':fix()
