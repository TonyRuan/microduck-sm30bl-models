"""Trim the backsides only where the lateral assembly sweep blocks placement.

Coordinates for the cutter use the two axes orthogonal to the principal exit
axis and height along the sheared withdrawal vector. The largest stationary
depth blocks the entire column below it. Preserve the circular seating lands,
the service face bosses and the battery tray access bosses, then check the
result against the original moving and fixed mesh surfaces independently.
"""
from mouth import *
import argparse,hashlib
from scipy.ndimage import maximum_filter,minimum_filter,label,find_objects
from functools import lru_cache

DIR={32:[.01,1.,.1],33:[.01,-1.,.1],35:[.10,-1.,.05],36:[.05,1.,.03]}
DEG=20.

def transformed(st,i,deg):
    mesh=st.mesh(i)
    if deg and st.parts[i]['motion']=='mouth':mesh.apply_transform(mouth_transform(deg))
    return mesh

def mounted_skin(st,k):
    a,indices=prepare(st,k)
    name=st.names[a].split('/')[-1]
    raw=trimesh.load_mesh(MODEL/(name+'.stl'))
    return name,raw,indices

def affine(direction):
    v=np.array(direction);main=np.argmax(np.abs(v))
    n=np.sign(v[main]);T=np.eye(4);others=[i for i in range(3) if i!=main]
    T[:3,:3]=np.eye(3)[others+[main]]
    T[2,main]=n
    for axis,index in enumerate(others):T[axis,main]=-v[index]/v[main]
    return T

def height(mesh,xy,top=True):
    z=mesh.bounds[1,2]+6. if top else mesh.bounds[0,2]-6.
    src=np.column_stack((xy,np.full(len(xy),z)))
    lines=np.zeros_like(src);lines[:,2]=-1 if top else 1
    rays=RayMeshIntersector(mesh)
    loc,idx,tri=rays.intersects_location(src,lines,multiple_hits=False)
    result=np.full(len(src),-1e3 if top else 1e3)
    result[idx]=loc[:,2]
    return result

def surface(x0,y0,pitch,depth,bottom):
    m,n=depth.shape
    x,y=np.mgrid[:m,:n]
    xyz=np.stack((x0+x*pitch,y0+y*pitch,depth),axis=2).reshape(-1,3)
    p=np.arange(m*n).reshape(m,n)
    a,b,c,d=[t.ravel() for t in [p[:-1,:-1],p[1:,:-1],p[1:,1:],p[:-1,1:]]]
    loop=np.hstack((p[:-1,0],p[-1,:-1],p[:0:-1,-1],p[0,:0:-1]))
    base=xyz[loop].copy();base[:,2]=bottom
    center=np.mean(base,axis=0)
    q=np.arange(len(loop))+len(xyz)
    V=np.vstack((xyz,base,center))
    next_p=np.roll(loop,-1);next_q=np.roll(q,-1)
    F=np.vstack([np.column_stack((a,b,c)),np.column_stack((a,c,d)),
                 np.column_stack((q,next_q,next_p)),np.column_stack((q,next_p,loop)),
                 np.column_stack((next_q,q,np.full(len(loop),len(V)-1)))])
    s=md.Manifold(md.Mesh(np.array(V,dtype='f4',order='C'),np.array(F,dtype='u4',order='C')))
    assert s.status()==md.Error.NoError,s.status()
    return s.simplify(.005)

def sweep(stock,obstacles,direction,pitch=.135,margin=.22):
    T=affine(direction)
    unit=stock.copy().apply_transform(T)
    fixed=trimesh.util.concatenate(obstacles).apply_transform(T)
    low,high=unit.bounds
    start=low[:2]-2.0017
    size=np.ceil((high[:2]+2-start)/pitch).astype(int)+1
    x,y=np.mgrid[:size[0],:size[1]]
    xy=np.column_stack((x.ravel(),y.ravel()))*pitch+start
    obs=height(fixed,xy,True).reshape(size)
    own=height(unit,xy,False).reshape(size)
    radius=max(1,int(np.ceil(margin/pitch)))
    top=maximum_filter(obs,2*radius+1)+margin
    zone=maximum_filter((top>=minimum_filter(own,3)-.3).astype(np.int8),9)>0
    bottom=low[2]-5
    top=np.maximum(top,bottom+.7)
    R=np.linalg.inv(T)
    spans=find_objects(label(zone)[0]);pieces=[]
    for s1,s2 in spans:
        subset=top[s1,s2]
        if min(subset.shape)<3:continue
        x0,y0=start+np.array([s1.start,s2.start])*pitch
        raw=surface(x0,y0,pitch,subset,bottom)
        pieces.append(raw.transform(R[:3].tolist()))
    return md.Manifold.batch_boolean(pieces,md.OpType.Add)

def protect(name):
    p=next(p for n,p in ports() if n==name)
    C,N,U,V=[np.array(p[k]) for k in ['center','normal','u','v']]
    R=np.column_stack((U,V,N,C))
    seat=md.Manifold.cube([19.4,19.4,3.65]).translate([-9.7,-9.7,-.075]).transform(R.tolist())
    keep=[seat]
    lands=[pin(3.3,np.array(q),N,.01,3.49) for q in p['holes']]
    sign=1. if name.endswith('L') else -1.
    if name.startswith('head'):
        layout=read(OUT/'frame/placement.json')
        shift=np.array(layout['official_trunk_shift_before_scaling'])
        for z in (124.5,139.):
            P=(np.array([81.25,sign*31,z])+shift)*layout['scale']
            keep.append(pin(4.25,P,np.array([1.,0.,0.]),-6.7,.2))
            lands.append(pin(4.2,P,np.array([1.,0.,0.]),-6.6,0))
    else:
        data=read(OUT/'tray/tray.json')
        for x,z in data['holes_XZ_mm']:
            P=np.array([x,sign*data['tab_mating_plane_abs_y_mm'],z])
            keep.append(pin(5.3,P,np.array([0.,sign,0.]),-.1,6.1))
            lands.append(pin(5.2,P,np.array([0.,sign,0.]),0,6))
    return md.Manifold.batch_boolean(keep,md.OpType.Add),lands+[seat]

def bridge(name):
    if name.startswith('body'):return md.Manifold()
    # The mobile bill would sever the narrow connection of the original upper
    # lip. Bridge the 0.16 mm seam on the hidden side of the sloped side wall.
    sign=1. if name.endswith('L') else -1.
    y0=63.30-(.32 if sign>0 else 0.)
    return md.Manifold.cube([51.,1.12,3.4]).translate([76.,-1.12,347.]).transform([[1,0,0,0],[.0709*sign,sign,0,y0*sign],[0,0,1,0]])

def finish(stock,cutter,name):
    keep,lands=protect(name)
    original=solid(stock)
    insert=bridge(name)
    body=(original+insert)-(cutter-keep)
    parts=sorted(body.decompose(),key=lambda t:-t.volume())
    best=parts[0].simplify(.0005)
    mesh=as_mesh(best)
    result=dict(name=name,original_volume_mm3=original.volume(),new_volume_mm3=best.volume(),hidden_bridge_added_mm3=(insert-original).volume(),removed_pct=100*(1-best.volume()/original.volume()),
                islands_mm3=[p.volume() for p in parts[1:] if p.volume()>.01],port_losses_mm3=[float((original^land).volume()-(best^land).volume()) for land in lands],
                retained_faces=len(mesh.faces),volume=bool(mesh.is_volume),single_shell=len(mesh.split(only_watertight=False))==1)
    return mesh,result

def trial(st,k,deg=DEG,omit_bill=False,pitch=.135,margin=.22):
    name,stock,indices=mounted_skin(st,k)
    angle=deg if k>33 else 0.
    obstacles=[transformed(st,i,angle) for i in indices if not (omit_bill and st.names[i]=='skin/lower_bill')]
    v=DIR[k]
    cutter=sweep(stock,obstacles,v,pitch,margin)
    if k>33 and omit_bill:
        bill=st.mesh(st.names.index('skin/lower_bill'))
        cutter+=sweep(stock,[bill],[.14972880856,-.13716385375,.97916666667],pitch,margin)
    mesh,info=finish(stock,cutter,name)
    info.update(seq=k,angle_deg=angle,omit_bill=omit_bill,direction=v,pitch=pitch,margin=margin)
    print(info,flush=True)
    mesh.export(HERE/(name+'.stl'));(HERE/(name+'.json')).write_text(json.dumps(info,indent=2)+'\n')

if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('seq',type=int,nargs='*',default=[32,33,35,36])
    parser.add_argument('--margin',type=float,default=.22)
    parser.add_argument('--pitch',type=float,default=.135)
    parser.add_argument('--deg',type=float,default=DEG)
    parser.add_argument('--omit-bill',action='store_true')
    args=parser.parse_args();st=BooleanStation()
    for k in args.seq:trial(st,k,args.deg,args.omit_bill,args.pitch,args.margin)
