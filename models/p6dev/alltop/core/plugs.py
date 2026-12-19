"""Remove the expanded swept boxes of both hip-roll rear plugs in the trunk."""
from locate import *
from extract import clean,asstl
from scipy.spatial.transform import Rotation
from xml.etree import ElementTree as et
import fcl
k='trunk';Tmap=align(k)
def plug_cases():
    xml=et.parse(K/'simulation/seat.xml')
    with np.load(K/'geom/hardware.npz',allow_pickle=False)as f:
        for i,(name,j)in enumerate(json.loads(str(f['meta']))):
            if 'hip_roll/rear_plugs'not in name:continue
            key=name.split('_')[0]+'_hip_yaw';q=xml.find('.//joint[@name="'+key+'"]')
            lo,hi=np.rad2deg(np.fromstring(q.get('range'),sep=' ')).round(5)
            n=np.fromstring(q.get('axis'),sep=' ');assert np.allclose(n,[0,0,-1])
            center=np.array([4.858948,31.5*(1 if name.startswith('left')else -1),163.747952])
            m=tm.Trimesh(f['v'+str(i)],f['f'+str(i)])
            yield name,m,center,n,lo,hi
def tool(r=.575):
    offsets=tm.creation.icosphere(subdivisions=1,radius=r).vertices
    for name,m,c,n,lo,hi in plug_cases():
        Q=Rotation.from_rotvec(n*np.linspace(np.radians(lo),np.radians(hi),13)[:,None]).as_matrix()
        for q in m.split():
            assert len(q.vertices)==8 and abs(q.volume-q.convex_hull.volume)<.001
            pts=np.einsum('aij,bj->abi',Q,q.vertices-c)+c
            cloud=(pts.reshape(-1,3)[:,None]+offsets[None]).reshape(-1,3)
            yield solid(tm.convex.convex_hull(cloud))
def asfcl(m):
    b=fcl.BVHModel();b.beginModel(len(m.vertices),len(m.faces));b.addSubModel(m.vertices,m.faces);b.endModel()
    return fcl.CollisionObject(b)
def axis_clearance(m):
    a=asfcl(m);res=[];o=solid(m)
    for u,h in zip(hardware_mesh().split(),ports(k)[-1]['holes']):
        dr=fcl.DistanceResult();d=fcl.distance(asfcl(u),a,fcl.DistanceRequest(enable_nearest_points=True),dr)
        # non-load-bearing shoulder clearance check from 0.03 mm off seat
        q=pin(3.03,np.array(h),np.array([0.,0.,-1.]),3.53,5.25)
        res.append(dict(gap=d,nearest=dr.nearest_points,radius_3p03_intersect_mm3=(o^q).volume()))
    return res
def check(m):
    obj=asfcl(m);results={}
    for name,q,c,n,lo,hi in plug_cases():
        part=asfcl(q);hits=[];dmin=100.;worst=None
        samples=np.linspace(lo,hi,int(round((hi-lo)*10))+1)
        for x,R in zip(samples,Rotation.from_rotvec(n*np.radians(samples[:,None])).as_matrix()):
            part.setTransform(fcl.Transform(R,c-R@c))
            if fcl.collide(obj,part,fcl.CollisionRequest(),fcl.CollisionResult()):hits.append(x)
            d=fcl.distance(obj,part,fcl.DistanceRequest(),fcl.DistanceResult())
            if d<dmin:dmin=d;worst=x
        rr=np.linalg.norm(np.cross(q.vertices-c,n),axis=1).max()
        results[name]=dict(range_deg=[lo,hi],step_deg=.1,samples=len(samples),hits=len(hits),min_gap=dmin,worst_deg=worst,lower_bound=dmin-rr*np.deg2rad(.05))
    return results
def generate():
    src=D/'trials/trunk_97';info=read(src/'spec.json');old=tm.load(src/'cad.stl');b=solid(old)
    for radius in [.615,.635,.68,.71,.74,.765]:
        g=b
        for punch in tool(radius):
            if (b^punch).volume()>1.e-7:g=g-punch
        m=clean(mesh(max(g.decompose(),key=lambda u:u.volume())),Tmap)
        u=asstl(m);v=asstl(m.copy().apply_transform(Tmap))
        print('removed',radius,b.volume()-u.volume,u.is_volume,v.is_volume,flush=True)
        if not(u.is_volume and v.is_volume and u.body_count==v.body_count==1):continue
        if abs((solid(u)-b).volume())>.002:continue
        dest=D/'trials/trunk_100';dest.mkdir(exist_ok=True)
        m.export(dest/'cad.stl');m.apply_transform(Tmap).export(dest/'print.stl')
        print('ready',flush=True)
        a=check(u);print(a,flush=True)
        h=check(v.apply_transform(np.linalg.inv(Tmap)));print(h,flush=True)
        if not all(r['lower_bound']>=.5 and not r['hits'] for q in (a,h)for r in q.values()):continue
        before=check(old);neck=axis_clearance(u);print(before,neck,flush=True)
        diag=dict(offset_radius=radius,removed_mm3=b.volume()-u.volume,baseline97=before,cad=a,print_inverse=h,neck_seats=neck)
        info.update(plug_clearance=diag,volume=float(u.volume))
        (dest/'spec.json').write_text(json.dumps(info,indent=2,default=lambda q:q.tolist()))
        (D/'plug_clearance.json').write_text(json.dumps(diag,indent=2,default=lambda q:q.tolist()))
        return
    raise RuntimeError('no sweep candidate')
if __name__=='__main__':generate()
