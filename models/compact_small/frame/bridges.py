"""Compact custom links with 3.5 mm interface pads and ribbed straps.
The planner preserves the official axes and routes each fixed link independently.
"""
import collections,heapq,itertools,json,math,sys
import numpy as np
import trimesh
import manifold3d as md
from scipy.ndimage import distance_transform_edt
from scipy.spatial import ConvexHull
from layout import OUT,ROOT,read,dump,create,SCALE,OPTIONS,publish,port_record,transform_box,boxes
PITCH=2.0
THICK=3.5
MIN=np.array([-132.,-162.,-10.])
MAX=np.array([145.,162.,480.])
def vec(a): return np.array(a,dtype=float)
def norm(a): return a/np.linalg.norm(a)
def idx(p): return np.rint((p-MIN)/PITCH).astype(int)
def worldindex(p):return MIN+np.array(p)*PITCH
def cuboid(lo,hi):return md.Manifold.cube((np.array(hi)-lo).tolist()).translate(lo)
def cyl(a,b,r,segs=32):
    a,b=vec(a),vec(b);d=b-a
    z=norm(d);x=norm(np.cross(np.eye(3)[np.argmin(abs(z))],z));y=np.cross(z,x)
    return md.Manifold.cylinder(np.linalg.norm(d),r,r,segs).transform(np.column_stack((x,y,z,a)).tolist())
def frame_box(center,axes,half):
    xyz=np.column_stack(axes)
    if np.linalg.det(xyz)<0:xyz[:,0]*=-1
    return md.Manifold.cube((2*np.array(half)).tolist(),center=True).transform(np.column_stack((xyz,center)).tolist())
def mesh(solid):
    m=solid.to_mesh()
    return trimesh.Trimesh(vertices=m.vert_properties[:,:3],faces=m.tri_verts)
def pp(j,n,t):
    out=port_record(j,n,t)
    for k in ('center','normal','u','v','holes'):out[k]=vec(out[k])
    return out
def pbox(p,depth=3.5,headspace=False):
    n,u,v=[p[k] for k in ('normal','u','v')]
    hx=9.1 if p['local_port']=='moving' else 9.55
    hy=9.55
    return frame_box(p['center']+n*(depth/2),[u,v,n],[hx,hy,depth/2])
def cells(j):
    # Actual fixed plate extends between its four tapped holes.
    extra=np.array([[[-17,-20,7],[-14.5,0,27]], [[14.5,-20,7],[17,0,27]],
                    [[-9.0,18,7],[9.0,20.5,27]]])
    return [b for jo in j.values() for b in transform_box(np.array(jo['matrix']),np.concatenate((boxes,extra)))]
def actual_cells(j):
    base=ROOT/'compact_small/outputs/joint'
    sources=[*[base/d['mesh'] for d in read(base/'joint_parts.json')['parts'].values()],base/'rear_plugs.stl',base/'fixed_hardware.stl',base/'moving_hardware.stl']
    vertices=[]
    for path in sources:
        m=trimesh.load_mesh(path)
        for shell in m.split(only_watertight=False):vertices.append(shell.voxelized(1.35).fill().points)
    v=np.unique(np.round(np.vstack(vertices),2),axis=0)
    g=np.zeros(idx(MAX)+1,dtype=bool)
    for jo in j.values():
        m=np.array(jo['matrix']);indices=idx(v@m[:3,:3].T+m[:3,3])
        g[tuple(indices.T)]=1
    return g

def link_specs(j):
    specs={}
    def make(name,motion,ports,hub=None):
        specs[name]=dict(motion=motion,ports=[pp(j,*i) for i in ports],hub=hub)
    for side in ['left','right']:
        k=lambda a:side+'_'+a
        # Hip roll holder on outer (+/- global Y) side. The inverted pitch motor
        # presents a moving flange to the hip bracket and the case to the thigh.
        outer='fixed+' if side=='left' else 'fixed-'
        make(k('yaw_roll'),k('hip_yaw'),[(k('hip_yaw'),'moving'),(k('hip_roll'),outer)])
        make(k('roll_pitch'),k('hip_roll'),[(k('hip_roll'),'moving'),(k('hip_pitch'),'moving')])
        # Shin follows rear aspect of the shank; original qpos=0 knee stays bent.
        front='fixed+' if side=='left' else 'fixed-'
        make(k('shin'),k('knee'),[(k('knee'),'moving'),(k('ankle'),front)])
    make('trunk',None,[('left_hip_yaw','fixed-'),('right_hip_yaw','fixed+'),('neck_pitch','moving')],[-28,0,228])
    make('neck_rear','neck_pitch',[('neck_pitch','fixed-'),('head_pitch','fixed+')])
    make('neck_front','neck_pitch',[('neck_pitch','fixed+'),('head_pitch','fixed-')])
    make('head_pitch_yaw','head_pitch',[('head_pitch','moving'),('head_yaw','moving')])
    make('head_yaw_roll','head_yaw',[('head_yaw','fixed+'),('head_roll','moving')])
    make('head_carrier','head_roll',[('head_roll','fixed+'),('mouth','fixed+')])
    return specs
def mark(grid,bounds):
    lo,hi=idx(bounds[0]),idx(bounds[1])
    lo=np.maximum(lo,0);hi=np.minimum(hi,np.array(grid.shape)-1)
    if np.min(hi-lo)>=0:grid[tuple(slice(a,b+1) for a,b in zip(lo,hi))]=True
def clearance(b,other,extra):
    g=np.zeros(idx(MAX)+1,dtype=bool)
    if isinstance(b,np.ndarray):g |= b
    else:
        for a in b:mark(g,a)
    for p in other:mark(g,mesh(pbox(p,4)).bounds)
    for m in extra:
        # Rasterize cross sections from previously built struts and plates,
        # retaining concavity of U brackets rather than blocking their AABBs.
        vox=m.voxelized(PITCH).fill().points
        ix=idx(vox);ix=ix[(ix>=0).all(1)&(ix<g.shape).all(1)]
        g[tuple(ix.T)]=1
    return distance_transform_edt(~g,sampling=PITCH)
DELTAS=np.array([d for d in itertools.product([-1,0,1],repeat=3) if any(d)])
def astar(field,start,end,rad=5.0):
    a=tuple(idx(start));b=tuple(idx(end));B=np.array(b);A=np.array(a)
    def ok(k):return field[k]>rad
    if not(ok(a) and ok(b)):raise ValueError(('blocked-end',a,round(field[a],2),b,round(field[b],2)))
    costs={a:0};prev={}
    queue=[(np.linalg.norm(B-A),0,a)]
    while queue:
        _,cost,i=heapq.heappop(queue)
        if cost>costs.get(i,1e9):continue
        if i==b:break
        at=np.array(i);cc=at+DELTAS
        valid=(cc>0).all(axis=1)&(cc<(np.array(field.shape)-1)).all(axis=1)
        cc=cc[valid];ds=DELTAS[valid]
        dfield=field[tuple(cc.T)]
        # Mild cost near obstacles encourages one to two mm of free space.
        okc=dfield>rad;cc=cc[okc];ds=ds[okc];dd=dfield[okc]
        newcosts=cost+np.linalg.norm(ds,axis=1)*(1+1.4/(1+dd-rad)**1.25)
        hs=np.linalg.norm(cc-B,axis=1)
        for co,h,node in zip(newcosts,hs,cc.tolist()):
            node=tuple(node)
            if co>=costs.get(node,1e9):continue
            costs[node]=co;prev[node]=i;heapq.heappush(queue,(co+h,co,node))
    if b not in prev and a!=b:raise ValueError('No free neutral route')
    route=[b]
    while route[-1]!=a:route.append(prev[route[-1]])
    pts=[vec(start)]+[worldindex(i) for i in route[::-1][1:-1]]+[vec(end)]
    # Straighten the lattice path while keeping a clearance reserve.
    def los(a,b):return np.min(field[tuple(idx(np.linspace(a,b,int(np.linalg.norm(a-b)/.7)+2)).T)])>rad
    result=[pts[0]]
    while np.linalg.norm(result[-1]-pts[-1])>.01:
        i=next(i for i in range(len(pts)-1,-1,-1) if los(result[-1],pts[i]))
        if np.allclose(result[-1],pts[i]):raise ValueError('path block')
        result.append(pts[i]);pts=pts[i:]
    return result
def link_ribbon(path,width=10.2,thick=3.8,ribs=1.35):
    # Flat primary web with edge return ribs. Convex collars at bends preserve
    # dimensions through adjoining segments and give positive material overlap.
    ps=[]
    for p in path:
        if not ps or np.linalg.norm(p-ps[-1])>.1:ps.append(vec(p))
    path=ps; segments=[]
    # Width direction minimises rotation along bends. It is explicitly chosen
    # perpendicular to the straight route, then parallel transported.
    vectors=[norm(b-a) for a,b in zip(path,path[1:])]
    diffs=np.array(vectors)
    vals,vecs=np.linalg.eigh(diffs.T@diffs)
    w=vecs[:,0]
    prev=None
    for i,(a,b,t) in enumerate(zip(path,path[1:],vectors)):
        trial=w-t*(t@w)
        if np.linalg.norm(trial)<.01:trial=np.cross(t,np.eye(3)[np.argmin(abs(t))])
        w=norm(trial);n=norm(np.cross(w,t));mid=(a+b)/2;length=np.linalg.norm(b-a)
        mats=[frame_box(mid,[w,t,n],[width/2,length/2+.09,thick/2])]
        for s in [-1,1]:
            mats.append(frame_box(mid+s*w*(width/2-1.)+n*(thick/2+.5*ribs-.05),[w,t,n],[1.,length/2+.09,.5*ribs+.05]))
        segments.extend(mats)
        end=frame_box(b,[w,t,n],[width/2,.15,thick/2])
        start=frame_box(a,[w,t,n],[width/2,.15,thick/2])
        if prev is not None:segments.append(md.Manifold.batch_hull([prev,start]))
        prev=end
    return md.Manifold.batch_boolean(segments,md.OpType.Add)
def thin_neck(p,q):
    plate=[pbox(p),pbox(q)]
    # Both interface normals coincide; constant thickness and I-section lips.
    a,b=p['center']+p['normal']*1.75,q['center']+q['normal']*1.75
    t=norm(b-a);n=p['normal'];w=norm(np.cross(n,t))
    m=(a+b)/2;h=np.linalg.norm(a-b)/2
    plate.append(frame_box(m+.55*n,[w,t,n],[6.75,h,1.75]))
    for side in (-1,1):
        plate.append(frame_box(m+w*side*5.75+n*1.8,[w,t,n],[1.,h-9.5,1.55]))
    return md.Manifold.batch_boolean(plate,md.OpType.Add)
def finish(s,ports):
    cuts=[]
    for p in ports:
        n=p['normal']
        for h in p['holes']:
            cuts+=[cyl(h-n,h+n*12,1.7), cyl(h+n*THICK,h+n*12,3)]
    return s-md.Manifold.batch_boolean(cuts,md.OpType.Add)
def run():
    state=publish();j=state['joints'];specs=link_specs(j); b=actual_cells(j)
    others=[p for obj in specs.values() for p in obj['ports']]
    for r in state['skin_ports'].values():
        p={k:(vec(u) if k in ('center','normal','u','v','holes') else u) for k,u in r.items()}
        others.append(p)
    allparts={};pathslog={}
    thighs = [trimesh.load_mesh(path) for path in (ROOT/'compact_small/outputs/thigh').glob('*_thigh.stl')]
    extra=[]
    tray=ROOT/'compact_small/outputs/tray/rear_tray.stl'
    if tray.exists():extra.append(trimesh.load_mesh(tray))
    for name in ['neck_rear','neck_front','trunk','head_pitch_yaw','head_yaw_roll','head_carrier','left_yaw_roll','right_yaw_roll','left_roll_pitch','right_roll_pitch','left_shin','right_shin']:
        spec=specs[name];ports=spec['ports']
        if name.startswith('neck_'): solid=thin_neck(*ports)
        else:
            field=clearance(b,[p for p in others if all(id(p)!=id(t) for t in ports)],list(allparts.values())+thighs+extra)
            paths=[];shapes=[pbox(p) for p in ports]
            pathslog[name]=[]
            ends=[]
            custom={}
            for i,p in enumerate(ports):
                c=p['center'];n=p['normal'];end=c+n*11.0
                if name.endswith('_yaw_roll') and i==0:
                    # Inner-facing hip forks have a 15 mm inter-fork gap.
                    # Two 3.5mm blades leave tangentially and clear the neighbor.
                    top=c+n*THICK/2
                    bottom=top+[0,0,-43]
                    shapes.append(frame_box((top+bottom)/2,[np.array([1,0,0]),n,np.array([0,0,1])],[5.5,THICK/2,21.6]))
                    end=bottom;custom[i]=True
                if name.endswith('_roll_pitch') and i==0:
                    # Leave laterally between crossed yaw and roll housings.
                    lateral=np.array([0.,1. if name.startswith("left") else -1.,0.])
                    t=norm(lateral-n*(n@lateral));w=norm(np.cross(t,n))
                    top=c+n*THICK/2;end=top+t*29.
                    shapes.append(frame_box((top+end)/2,[w,n,t],[6.0,THICK/2,14.6]))
                    custom[i]=True
                if name.endswith('_shin') and i==0:
                    # A forward-facing flange extension clears the next servo ear.
                    t=np.array([1.,0,0]);w=norm(np.cross(t,n))
                    top=c+n*THICK/2;end=top+t*27.
                    shapes.append(frame_box((top+end)/2,[w,n,t],[6.,THICK/2,13.6]))
                    custom[i]=True
                ends.append(end)
            pairs=[(ends[i],vec(spec['hub'])) for i in range(len(ends))] if spec['hub'] else [(ends[0],ends[1])]
            for i,(start,end) in enumerate(pairs):
                try: route=astar(field,start,end)
                except Exception as err:
                    print('FAILED',name,start,end,err,flush=True);raise
                if i not in custom:route=[ports[i]['center']+ports[i]['normal']* THICK/2]+route
                if not spec['hub']:route.append(ports[-1]['center']+ports[-1]['normal']*THICK/2)
                shapes.append(link_ribbon(route))
                pathslog[name].append([p.round(3).tolist() for p in route])
            solid=md.Manifold.batch_boolean(shapes,md.OpType.Add)
        solid=finish(solid,ports)
        m=mesh(solid)
        if not m.is_volume or len(m.split())!=1:raise Exception(('open',name, len(m.split()),m.is_volume))
        allparts[name]=m
        folder=OUT/'STL';folder.mkdir(parents=True,exist_ok=True);m.export(folder/(name+'.stl'))
        print(name,round(m.volume/1000,2),flush=True)
    data={n:dict(mesh='STL/'+n+'.stl',motion=specs[n]['motion'],volume_cm3=round(m.volume/1000,4),
                  ports=[{k:(v.tolist() if hasattr(v,'tolist') else v) for k,v in p.items()} for p in specs[n]['ports']]) for n,m in allparts.items()}
    state['links']=data;state['routes']=pathslog;dump(OUT/'placement.json',state)
    return state
if __name__=='__main__':run()
