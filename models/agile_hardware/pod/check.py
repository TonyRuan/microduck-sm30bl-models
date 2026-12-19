"""CAD cross-link, interface and tool-path audit in millimetres. Run in microduck-cad-env."""
from pathlib import Path
import json, hashlib, math
import numpy as np, fcl, trimesh as tm, manifold3d as md
from scipy.spatial.transform import Rotation
from shapely.geometry import Point, Polygon
D=Path(__file__).resolve().parent
TRAIN=D.parents[1]/'fit_42/training'
G=TRAIN/'cad_guard'
g=json.loads((G/'geometry.json').read_text())
neck=g['joints']['neck_pitch']
axis=np.array(neck['axis']); center=np.array(neck['center'])
layout=json.loads((D/'layout.json').read_text())
X=layout['X']
new=['pod_hood','pod_face','pod_bill','pod_hardware']
mesh={n:tm.load_mesh(D/'cad'/(n+'.stl')) for n in new}
same=[];fixed=[];removed=[];link={}
with np.load(G/'triangles.npz') as inp:
    for i,c in enumerate(g['components']):
        name=c['name']; mover=c['motion']
        if name.startswith(('head','mouth','neck_front','neck_rear','neck_pitch/fixed_negative_port_')) or mover in ('head_roll','head_pitch','head_yaw','mouth'):
            removed.append(name);continue
        mesh[name]=tm.Trimesh(inp['v'+str(i)],inp['f'+str(i)])
        (same if mover=='neck_pitch' else fixed).append(name)
        link[name]=mover
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def solid(m):
    s=md.Manifold(md.Mesh(np.array(m.vertices,np.float32),np.array(m.faces,np.uint32)))
    assert s.status()==md.Error.NoError
    return s
def bvh(m):
    b=fcl.BVHModel()
    b.beginModel(len(m.vertices),len(m.faces));b.addSubModel(np.asarray(m.vertices,float),np.asarray(m.faces,np.int32));b.endModel()
    return fcl.CollisionObject(b)
obj={n:bvh(m) for n,m in mesh.items()}
def gap(a,b):return fcl.distance(obj[a],obj[b],fcl.DistanceRequest(),fcl.DistanceResult())
def static():
    hits=[]; checked=[]
    for i,n in enumerate(new):
        for m in list(mesh)[i+1:]:
            if np.any(np.minimum(mesh[n].bounds[1],mesh[m].bounds[1])-np.maximum(mesh[n].bounds[0],mesh[m].bounds[0])<-.001):continue
            vol=(solid(mesh[n])^solid(mesh[m])).volume()
            v=dict(a=n,b=m,volume_mm3=vol)
            checked.append(v)
            if vol>.0001:hits.append(v)
    print('static',len(checked),hits,flush=True)
    return dict(hits=hits,boolean_tests=checked)
def sweep_degrees(degrees):
    order=fixed
    lo,hi=np.asarray([mesh[n].bounds for n in order]).transpose(1,0,2)
    hits=[];rows=[]
    for a in degrees:
        rot=Rotation.from_rotvec(axis*np.radians(a)).as_matrix()
        t=center-rot@center
        tr=fcl.Transform(rot,t)
        for n in new:
            obj[n].setTransform(tr)
            box=mesh[n].bounding_box.vertices@rot.T+t
            dist=np.linalg.norm(np.maximum(0,np.maximum(lo-box.max(axis=0),box.min(axis=0)-hi)),axis=1)
            best=1e5;closest=None
            for j in dist.argsort():
                if dist[j]>best+.0001:break
                m=order[j]
                d=gap(n,m)
                if d<1e-5:
                    A=solid(mesh[n]).transform(np.column_stack([rot,t]))
                    volume=(A^solid(mesh[m])).volume()
                    hits.append(dict(deg=float(a),a=n,b=m,volume_mm3=volume))
                if d<best:best=max(0.,d);closest=m
            rows.append(dict(deg=float(a),a=n,b=closest,gap_mm=best))
    for n in new:obj[n].setTransform(fcl.Transform())
    result={}
    for n in new:
        radius=float(np.linalg.norm((mesh[n].vertices-center)[:,[0,2]],axis=1).max())
        bound=radius*np.radians(np.diff(degrees).max())/2
        for name,limits in [('full',[min(degrees),max(degrees)]),('walk',[-5,6])]:
            rows_n=[r for r in rows if r['a']==n and limits[0]<=r['deg']<=limits[1]]
            x=min(rows_n,key=lambda r:r['gap_mm'])
            result.setdefault(name,{})[n]=dict(**x,continuous_lower_bound_mm=x['gap_mm']-bound)
    print('sweep',len(hits),hits[:1],hits[-1:],result,flush=True)
    (D/'neck_sweep.json').write_text(json.dumps(dict(rows=rows,hits=hits),indent=1)+'\n')
    return dict(ranges=result,hits=len(hits),samples=len(degrees))
def walking_legs():
    # For a neutral vertex v use ||T0*T1*v-v|| <= ||T0*v-v||+||T1*v-v||.
    # Every axis rotates about the CAD position. Include every ancestor only once.
    lim=json.loads((TRAIN/'model/walk_limits_deg.json').read_text())
    def bounds(name,chain,triangles):
        v=mesh[name].vertices;r=np.zeros(len(v))
        while chain:
            j=g['joints'][chain]
            th=np.radians(max(map(abs,lim[chain])))
            assert th<np.pi
            r+=2*np.sin(th/2)*np.linalg.norm(np.cross(v-j['center'],j['axis']),axis=1)
            chain=j['parent']
        a,b=v-r[:,None],v+r[:,None]
        if triangles:
            f=mesh[name].faces
            return a[f].min(axis=1),b[f].max(axis=1)
        return a.min(axis=0),b.max(axis=0)
    moving={n:bounds(n,link[n],False) for n in fixed if link[n]}
    gaps={}
    for n in new:
        low,hi=bounds(n,'neck_pitch',True)
        d,k=min((np.linalg.norm(np.maximum(0,np.maximum(a-hi,low-b)),axis=1).min(),name) for name,(a,b) in moving.items())
        gaps[n]=dict(other=k,minimum_lower_bound_mm=d)
    return dict(moving_leg_components=len(moving),bounds=gaps,angles_deg=lim)
def fasteners():
    def section(n,x):
        s=mesh[n].section([1,0,0],[X+x,0,0])
        assert s.is_closed
        return [Polygon(p[:,1:]) for p in s.discrete]
    def distance(curves,p):
        targets=[c for c in curves if c.contains(p)]
        return min(r.exterior.distance(p) for r in targets)
    def cyl(x0,x1,y,z,r=3,n=64):
        if n>6:r=r/np.cos(np.pi/n)
        return md.Manifold.cylinder(x1-x0,r,r,n).transform([[0,0,1,X+x0],[1,0,0,y],[0,1,0,z]])
    front_outer=section(new[0],-1)
    mount_outer=section(new[0],-3.15)
    face_holes=section(new[1],2)
    bill_holes=section(new[2],2)
    nuts=section(new[3],-3)
    parts={p:solid(mesh[p]) for p in new[:3]}
    pins=mesh[new[3]].split()
    assert len(pins)==6
    stems=mesh['neck_pitch/fixed_positive_port_shanks'].split()
    heads=mesh['neck_pitch/fixed_positive_port_heads'].split()
    neck_nuts=[u for u in mesh['neck_pitch/fixed_hardware'].split() if u.bounds[0,0]>X-10]
    assert len(neck_nuts)==4
    def nearest(items,y,z):
        return min(items,key=lambda m:np.linalg.norm(m.bounds.mean(axis=0)[1:]-[y,z]))
    def overlap(cutter):
        return sum(max(0.,(cutter^s).volume()) for s in parts.values())
    q=[]
    for i,(y,z) in enumerate(layout['pins']+layout['mount']):
        point=Point(y,z)
        h=3.36 if i<4 else 3.4 if i<6 else 0.
        t=10 if i<6 else 8
        radii=[distance(front_outer,point)]
        if i<6:radii.append(distance(face_holes if i<4 else bill_holes,point))
        else:radii.append(distance(mount_outer,point))
        current=nearest(pins if i<6 else stems,y,z)
        err=np.linalg.norm(current.bounds.mean(axis=0)[1:]-np.array([y,z]))
        tail=current.bounds[0,0]
        tip=(current if i<6 else nearest(heads,y,z)).bounds[1,0]
        row=dict(center_yz=[y,z],nominal_length_mm=t,through_radii_mm=radii,
                 conservative_nominal_radial_gap_mm=min(radii)-1.5-err,
                 axis_offset_from_layout_mm=err,
                 hardware_length_with_cap_mm=tip-tail,
                 front_6mm_cylinder_overlap_mm3=overlap(cyl(h+.00001,120,y,z)),
                 shaft_overlap_mm3=overlap(cyl(h-t,h,y,z,1.5)))
        if i<6:
            row['nut_insertion_overlap_mm3']=overlap(cyl(-120,-2.00001,y,z,5.5/3**.5,6))
            row['nut_AF_gap_mm']=2*(distance(mount_outer,point)-distance(nuts,point))
            row['nominal_extra_thread_mm']=X-4.4-tail
        else:
            row['nominal_extra_thread_mm']=nearest(neck_nuts,y,z).bounds[0,0]-tail
            row['min_head_edge_ligament_mm']=max(mount_outer,key=lambda a:a.area).exterior.distance(point)-2.85
        q.append(row)
    return q
def insertion():
    # Front mounting screws installed last. Everything above the split clears
    # the complete retained robot vertically; below it check an X separating plane.
    other=[n for n in fixed+same if not n.startswith('neck_pitch/fixed_positive_port_')]
    split=257.
    high=max(mesh[n].bounds[1,2] for n in other)
    front=max(mesh[n].bounds[1,0] for n in other)
    back=min(solid(mesh[n]).trim_by_plane((0,0,-1),-split).bounding_box()[0] for n in new)
    assert split>high and back>=front-.0001
    return dict(z_split_mm=split,z_robot_max_mm=high,x_robot_max_mm=front,x_pod_below_split_min_mm=back)
def main():
    r=dict(hashes={n:sha(D/'cad'/(n+'.stl')) for n in new},removed=removed,retained=len(fixed)+len(same),moving=same)
    r['static']=static()
    r['walking_bounds']=walking_legs()
    r['fasteners']=fasteners()
    r['insertion']=insertion()
    print('mount',r['insertion'],r['walking_bounds']['bounds'],flush=True)
    for fastener in r['fasteners']:print(fastener,flush=True)
    r['sweep']=sweep_degrees(np.arange(-55,17.01,.25))
    r['as_designed_pass']=bool(not r['static']['hits'] and not r['sweep']['hits']
          and all(v['continuous_lower_bound_mm']>0 for v in r['sweep']['ranges']['full'].values())
          and all(v['minimum_lower_bound_mm']>0 for v in r['walking_bounds']['bounds'].values())
          and all(v['nominal_extra_thread_mm']>0 and v['conservative_nominal_radial_gap_mm']>0
                  and v.get('nut_AF_gap_mm',1)>0 and v.get('min_head_edge_ligament_mm',1)>0
                  and max(v['front_6mm_cylinder_overlap_mm3'],v['shaft_overlap_mm3'],v.get('nut_insertion_overlap_mm3',0))<.0001
                  for v in r['fasteners']))
    (D/'pod_check.json').write_text(json.dumps(r,indent=2)+'\n')
    assert r['as_designed_pass'],'Review pod_check.json'
if __name__=='__main__':main()
