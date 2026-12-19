"""Flat single-piece front for the no-camera 15-DOF test rig. All lengths in mm."""
from pathlib import Path
import json,sys,hashlib
D=Path(__file__).resolve().parent
sys.path.insert(0,str(D.parents[1]/'fit_42/paths/face'))
from tools_face import md,tm,np,solid,as_mesh,pin,component,centers,REVISIONS,BooleanStation,facings,fcl
M=md.Manifold
def slab(cs,h,z=0):
    return cs.extrude(h).translate((0,0,z))
def disk(y,z,r,h,base=0):
    return M.cylinder(h,r,r,100).translate((y,z,base))
def ring(y,z,r,inner,h,start):
    return disk(y,z,r,h,start)-disk(y,z,inner,h+.4,start-.2)
def build():
    raw=solid(tm.load_mesh(REVISIONS/'face.stl'))
    # local bed X=world Y ; bed Y=world Z ; bed Z=world X-130
    frame=raw.transform([[0,1,0,0],[0,0,1,0],[1,0,0,-130]])
    edge=max(frame.slice(1.).to_polygons(),key=lambda a:np.prod(np.ptp(a,axis=0)))
    outline=md.CrossSection([edge]).simplify(.03).offset(-.14,quality=32).simplify(.025)
    s=slab(outline,1.6)
    # Thin in-plane perimeter bead and ribs. Extra material stays over the plate.
    s+=slab(outline.offset(-1.1)-outline.offset(-2.55),1.30,1.50)
    v=-.16;z=380.70822
    s+=ring(v,z,24.8,23.15,1.50,1.50)
    s+=ring(v,z,18.4,15.65,3.90,1.50)
    s+=ring(v,z,13.2,11.8,2.50,1.50)
    s+=disk(v,z,9.3,1.3,1.5)
    s+=disk(v-3.25,z+3.1,2.4,.7,2.7)
    s+=ring(-38.56,391.90822,7.75,6.2,2.1,1.50)
    s+=disk(-38.56,391.90822,4.6,1.1,1.50)
    # Four raised M3 lands. Same 3.36 mm grip as the old panel.
    for _,y,b in centers():
        s+=disk(y,b,4.6,1.86,1.50)
        s-=disk(y,b,1.7,8,-1)
    for j in range(5):
        y=30.3+j*3.3
        h=(2,4,6,4,2)[j]
        cut=md.CrossSection.circle(.86,36).translate((y,z+h))+md.CrossSection.circle(.86,36).translate((y,z-h))
        s-=slab(cut.hull(),6,-1)
    for dx in (-4,0,4):s-=disk(-38.56+dx,370,1.1,5,-1)
    assert len(s.decompose())==1
    mesh=as_mesh(s)
    mesh.apply_translation(-mesh.bounds[0]);f=D/'face_one.stl';mesh.export(f)
    final=tm.load_mesh(f)
    print('export',final.is_volume,final.bounds,final.volume,len(final.split(only_watertight=False)))
    assert final.is_volume and len(final.split(only_watertight=False))==1
    assert solid(final).status()==md.Error.NoError
    local_min=np.array(s.bounding_box()[:3])
    final.apply_translation(local_min)
    final.apply_transform([[0,0,1,130],[1,0,0,0],[0,1,0,0],[0,0,0,1]])
    return final, dict(filename=f.name,sha256=hashlib.sha256(f.read_bytes()).hexdigest(),
                      bed_offset=local_min.tolist(),dimensions_mm=final.extents[[1,2,0]].tolist(),volume_mm3=final.volume,
                      com_cad_mm=final.center_mass.tolist(),unit_inertia_m2=(final.moment_inertia/final.volume*1e-6).tolist())
def check(obj,report):
    st=BooleanStation()
    a=solid(obj);new=component(obj.vertices,obj.faces)
    direction=np.array([1.,0.,0.])
    checks={}
    for i,key in enumerate(st.names):
        if key in facings:continue
        lo,hi=obj.bounds
        if np.any(lo>st.high[i]+.5) or np.any(hi[1:]<st.low[i,1:]-.5):continue
        dist=float(fcl.distance(new,st.solids[i],fcl.DistanceRequest(),fcl.DistanceResult()))
        volume=(a^st.body(i)).volume()
        print(key,'at rest',volume,dist)
        assert volume<.0001, (key,volume)
        stack=[(.005,float(st.high[i,0]-lo[0]+1))]
        n=0
        while stack:
            l,r=stack.pop();mid=(l+r)*.5
            new.setTranslation(direction*mid);n+=1
            gap=fcl.distance(new,st.solids[i],fcl.DistanceRequest(),fcl.DistanceResult())
            if gap>(r-l)/2+.00002:continue
            if gap<=0 or r-l<.00001:raise ValueError((key,mid,gap))
            stack.extend([(l,mid),(mid,r)])
        new.setTranslation(direction*0.)
        checks[key]=dict(rest_common_mm3=volume,rest_distance_mm=dist,exit_from_mm=.005,steps=n)
    panels=[]
    for c in centers():
        tool=pin(1.5,c,direction,-4.64,3.36)+pin(2.85,c,direction,3.366,125.)
        problems={}
        for i,key in enumerate(st.names):
            if key in facings:continue
            box=tool.bounding_box()
            if np.any(st.low[i]>box[3:]) or np.any(st.high[i]<box[:3]):continue
            v=(tool^st.body(i)).volume()
            if v>.0001:problems[key]=v
        assert not problems and (tool^a).volume()<.0001
        panels.append(dict(center_mm=c.tolist(),bolt_entry_intersections=problems,part_overlap_mm3=(tool^a).volume()))
    report.update(checks=checks,bolts=panels)
    (D/'check.json').write_text(json.dumps(report,indent=2)+'\n')
if __name__=='__main__': check(*build())
