"""Build and qualify the lateral-entry yaw bridge in neutral assembly coordinates."""
from cutter import *
from numba import njit
from scipy.ndimage import minimum_filter,gaussian_filter
import time
@njit
def zbuf(tris,h,anchor,grid):
    rows,cols=grid.shape
    for ti in range(len(tris)):
        tri=tris[ti]
        ux,uy,uz=tri[1]-tri[0]
        vx,vy,vz=tri[2]-tri[0]
        x,y,z=tri[0]
        det=ux*vy-vx*uy
        if abs(det)<1e-12:continue
        imin=max(0,int((min(x,x+ux,x+vx)-anchor[0])/h))
        imax=min(rows,int((max(x,x+ux,x+vx)-anchor[0])/h)+1)
        jmin=max(0,int((min(y,y+uy,y+vy)-anchor[1])/h))
        jmax=min(cols,int((max(y,y+uy,y+vy)-anchor[1])/h)+1)
        for i in range(imin,imax):
            dx=anchor[0]+h*i-x
            for j in range(jmin,jmax):
                dy=anchor[1]+h*j-y
                a=(dx*vy-dy*vx)/det;b=(ux*dy-uy*dx)/det
                if a>=-1e-6 and b>=-1e-6 and a+b<=1.000001:
                    grid[i,j]=min(grid[i,j],z+uz*a+vz*b)

def cutter(st,B,T,n,c,mode,h=.16):
    s=1. if n[1]>0 else -1.
    anchor=np.array([-5.,110.] if s>0 else [-65.,110.])
    xx,yy=np.meshgrid(np.arange(anchor[0],anchor[0]+70,h),np.arange(110.,185,h),indexing='ij')
    grid=np.full(xx.shape,35.)
    for b in B:
        m=st.mesh(b)
        tri=np.ascontiguousarray(m.triangles@T[:,:3].T)
        zbuf(tri,h,anchor,grid)
    return heighttool(grid,xx,yy,T,mode,n,c)
def heighttool(grid,xx,yy,T,mode,n=None,c=None):
    grid=minimum_filter(grid,7)-.43
    # Blur only inside the former silhouette, preserving a conservative lower envelope.
    grid=np.minimum(grid,gaussian_filter(grid,1.))
    bottom=np.stack([xx,yy,grid],axis=2).reshape(-1,3)
    rows,cols=grid.shape
    ll=np.arange(len(bottom)).reshape(rows,cols)
    idx=ll[:-1,:-1].ravel()
    tri=np.vstack([np.c_[idx,idx+1,idx+cols],np.c_[idx+1,idx+cols+1,idx+cols]])
    # CCW boundary as viewed from +Z.
    boundary=np.r_[ll[:-1,0],ll[-1,:-1],ll[:0:-1,-1],ll[0,:0:-1]]
    top=bottom[boundary].copy();top[:,2]=38.
    center=np.array([[np.mean(xx),np.mean(yy),38.]])
    verts=np.vstack([bottom,top,center])
    ii=boundary;jj=np.roll(ii,-1);kk=len(bottom)+np.arange(len(ii));mm=np.roll(kk,-1)
    faces=np.vstack([tri,np.c_[ii,jj,kk],np.c_[kk,jj,mm],np.c_[kk,mm,np.full_like(kk,len(verts)-1)]])
    f=md.Manifold(md.Mesh64(verts,np.asarray(faces,dtype=np.uint64))).simplify(.045)
    assert f.status()==md.Error.NoError
    g=f.transform(np.c_[T[:,:3].T,np.zeros(3)].tolist())
    if mode=='joint':
        g=g.trim_by_plane((-n).tolist(),-n@c+.00005)
    return g

def hullrect(boxes):
    return md.Manifold.batch_hull([md.Manifold.cube((np.asarray(b)-a).tolist()).translate(a) for a,b in boxes])

def clearance(st,s,kind):
    if kind=='roof':
        axis=np.array([[1.,0.,0.],[0.,1.,0.],[0.,0.,1.]])
        anchor=np.array([-45.,8. if s>0 else -65.])
        fixed=['skin/body_L' if s>0 else 'skin/body_R','rear_tray']
        bias=np.array([0.,0.,-165.])
    else:
        axis=np.array([[1.,0.,0.],[0.,0.,float(s)],[0.,float(-s),0.]])
        anchor=np.array([-45.,116. if s>0 else -184.])
        fixed=['trunk']
        bias=np.array([0.,0.,28.])
    h=.215
    xx,yy=np.meshgrid(np.arange(anchor[0],anchor[0]+36,h),np.arange(anchor[1],anchor[1]+70,h),indexing='ij')
    grid=np.full(xx.shape,35.);pos=np.array([4.858948,31.5*s,163.747952])
    for name in fixed:
        m=st.mesh(st.names.index(name))
        triangles=m.triangles[m.triangles[:,:,2].min(axis=1)<184]
        if kind=='roof':triangles=triangles[triangles[:,:,2].max(axis=1)>160]
        for ang in np.arange(-24.,24.1,.6):
            R=Rotation.from_rotvec([0.,0.,np.deg2rad(ang)]).as_matrix()
            tri=np.ascontiguousarray((triangles-pos)@(axis@R).T+axis@pos+bias)
            zbuf(tri,h,anchor,grid)
    return heighttool(grid,xx,yy,np.c_[axis,np.zeros(3)],kind).translate((-axis.T@bias).tolist())
def reinforce(st,s):
    strip=hullrect([([-32.5,39.,130.],[-25.75,51.,136.]),
                    ([-35.1,34.,141.],[-25.75,50.8,150.]),
                    ([-36.,28.,156.],[-25.75,47.,162.]),
                    ([-35.2,21.,163.],[-25.75,45.,168.]),
                    ([-32.6,19.,169.],[-25.75,38.,175.])])
    lower=hullrect([([-30.,45.,129.],[-17.7,52.,137.]),
                    ([-32.,45.,140.],[-26.,51.,144.])])
    strip=strip+lower
    if s<0:strip=strip.mirror([0.,1.,0.])
    return strip-clearance(st,s,'roof')-clearance(st,s,'trunk')
def one(st,seq):
    start=time.time()
    side=1 if seq==17 else -1
    A,B=membership(st,seq);a=A[0];name=st.names[a];source=st.body(a)
    p=next(p for rec,p in ports() if rec==name and p['joint'].endswith('hip_roll'))
    n=np.array(p['normal']);c=np.array(p['center'])
    T=frame(moves(side));cutters=[]
    for mode,ids in [('joint',[b for b in B if '/' in st.names[b]]),('link',[b for b in B if '/' not in st.names[b]]+[st.names.index(p['joint']+'/moving_port_heads')])]:
        print(name,mode,flush=True)
        f=cutter(st,ids,T,n,c,mode)
        print(name,mode,'cut',round((source^f).volume()),'faces',f.num_tri(),round(time.time()-start,1),flush=True)
        cutters.append(f)
    expanded=source+reinforce(st,side)
    shape=expanded-cutters[0]-cutters[1]
    if side<0:
        # Right side tab of the torso at z 197.96..198.92 intersects the old bridge beyond 19.5 deg.
        # Form the hull of the local clearance envelope in the neutral bridge frame.
        position=np.array([4.858948,-31.5,163.747952])
        block=md.Manifold.cube([6.,6.6,2.4]).translate([26.7,-15.8,197.25])
        envelope=[]
        for angle in np.arange(18.,23.1,.5):
            R=Rotation.from_rotvec([0.,0.,np.deg2rad(angle)]).as_matrix()
            envelope.append(block.transform(np.c_[R,position-R@position].tolist()))
        shape=shape-md.Manifold.batch_hull(envelope)
    pieces=sorted(shape.decompose(),key=lambda s:-s.volume());final=pieces[0]
    print(name,'source',source.volume(),'expanded',expanded.volume(),'cut piece',shape.volume(),'main',final.volume(),'components',[p.volume() for p in pieces[1:7]],flush=True)
    m=as_mesh(final.simplify(.00015))
    path=D/(name+'.stl')
    m.export(path);m=trimesh.load_mesh(path)
    print(name,'watertight',m.is_volume,'valid',solid(m).status(),'faces',len(m.faces),time.time()-start,flush=True)
    return m
if __name__=='__main__':
 st=StockStation()
 for seq in [17,26]:one(st,seq)
 from lip import stage
 from shutil import copy2
 copy2(D/'right_yaw_roll.stl',D/'before_lip/right_yaw_roll.stl')
 stage()
 copy2(D/'left_yaw_roll.stl',D/'before_clearance/left_yaw_roll.stl')
 from tilt_relief import FinalBench,run
 bench=FinalBench()
 out('tilt_relief.json',[run(bench,s) for s in [1,-1]])
 for name in ('left_yaw_roll.stl','right_yaw_roll.stl'):
    copy2(D/'candidate'/name,D/name)
