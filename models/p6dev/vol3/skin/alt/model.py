"""Independent 3D free cells on and under the shell; metric units mm."""
from pathlib import Path
import sys,json,hashlib
import numpy as np,trimesh as tm,manifold3d as md
import shapely as sh
from scipy.spatial import cKDTree
from scipy.ndimage import label
D=Path(__file__).resolve().parent
P=D.parents[2]
sys.path.append(str(P/'topo/body'))
import fem as F
from domain import classify,blocker
M=md.Manifold
B=P/'P6C/P6/simulation/assets';G=P/'alltop/P6G_Sim/P6/simulation/assets'
N=['body_L','body_R','face','lower_bill']
def save(f,v):Path(f).write_text(json.dumps(v,ensure_ascii=False,indent=1,default=lambda x:x.tolist())+'\n')
def solid(m):
    s=M(md.Mesh64(np.ascontiguousarray(m.vertices),np.ascontiguousarray(m.faces,dtype=np.uint64)));assert s.status()==md.Error.NoError
    return s
def mesh(o):
    a=o.to_mesh64();m=tm.Trimesh(a.vert_properties[:,:3],a.tri_verts)
    return m
def box(a,b):return M.cube(np.subtract(b,a)).translate(a)
def layout(k):
    p=tm.load(P/f'P6B_FDM/print/{k}.stl',process=False)
    b=tm.load(B/(k+'.stl'),process=False)
    X,_,e=tm.registration.procrustes(p.vertices,b.vertices,scale=False,reflection=False)
    assert e<1e-7,e
    if k=='face':return np.eye(4),X
    R=np.diag([1.,-1. if k=='body_R'else 1.,1.,1.])
    return np.linalg.inv(X)@R,R
def orig(k,old=B):
    if k=='face':return tm.load((P/'P6B_FDM/print'if old==B else P/'alltop/P6G_FDM/print')/(k+'.stl'))
    return tm.load(old/(k+'.stl')).apply_transform(layout(k)[1])
def plan(k):
    ref=orig(k);s=solid(ref);o=s
    if k=='face':
        # Only the four screw openings are functional. Refill prior ornamental windows.
        outline=max(s.slice(.1).to_polygons(),key=lambda v:abs(sh.Polygon(v).area))
        clean=md.CrossSection([outline]).extrude(float(np.float32(1.6)))
        for x,y in boss:clean-=M.cylinder(3.,5.,5.,48).translate((x,y,-.2))
        # Keep the exact existing outer edge, avoiding edge slivers.
        clean=clean^ (box([25,17,-1],[39,25,2])+box([97,23,-1],[116,42,2]))
        o=s+clean
        assert o.genus()==4,(s.genus(),o.genus())
        # Grow within the plate's original relief height; the back must stay flat on the bed.
        inner=md.CrossSection([outline]).offset(-5.).extrude(1.27).translate((0,0,1.42))
        for p,r in [(eye,19.4),([31.59,42.93],8.5)]+[(a,6.2)for a in boss]:inner-=M.cylinder(6,r,r,64).translate([*p,-1.])
        grow=inner
    elif k=='lower_bill':
        # Undo all three 3D pockets including the boundaries between old stiffeners
        inner=md.CrossSection.square((30,105)).offset(3.,md.JoinType.Round,quality=48).extrude(3.75).translate((98,-52.5,330.15))
        grow=inner
    else:
        # Use buried regions only. Offset the actual skin inside each outer boundary.
        g=[]
        for a,b,shift in [([-57,5,225],[-36.,21.,242.],[0,0,-1.65]),([-46.5,48.3,190],[-34.,53.,216.],[0,-1.45,0])]:
            g.append((o^box(a,b)).translate(shift))
        grow=M.batch_boolean(g,md.OpType.Add)
    stock=o+grow
    if k=="body_L":
        # Existing 15.25/22 degree roll, 68.5 degree pitch knee interference.
        # Remove all growth on this side, protect a +1.20 mm bounding box around each overlap.
        keep=solid(orig(k,G))
        a=box([-26.64,49.22,220.32],[-20.51,52.02,224.06])
        b=box([-47.71,46.07,192.83],[-40.94,49.73,203.26])
        stock=(stock-(box([-49,44,188],[-31,56,218])-s))-((a+b)-keep)
    rep=dict(prior_mm3=s.volume(),restored_mm3=o.volume()-s.volume(),growth_mm3=stock.volume()-o.volume(),stock_mm3=stock.volume(),genus=[s.genus(),o.genus(),stock.genus()])
    assert len(stock.decompose())==1
    return s,o,stock,rep
boss=np.array([[20.55,20.67],[20.55,43.87],[119.75,20.67],[119.75,43.87]])
eye=np.array([69.99,31.73])
def editable(k,p,original):
    xyz=p['cells']
    x,y,z=xyz.T
    if k=='face':
        boundary=max(solid(original).slice(.1).to_polygons(),key=lambda v:sh.Polygon(v).area)
        ok=sh.contains_xy(sh.Polygon(boundary).buffer(-3.9),x,y)
        for c,r in [(eye,19.),([31.59,42.93],8.2)]+[(v,6.)for v in boss]:
            ok&=np.hypot(x-c[0],y-c[1])>r
    elif k=='lower_bill':
        ok=(x>=94.)&(x<132.)&(abs(y)<57)&(z<334.4)
    else:
        ok=np.zeros(len(x),bool)
        for a,m in enumerate(classify(xyz,k[-1])):
            i,j=[l for l in range(3)if l!=a]
            m&=~sh.contains_xy(blocker(k[-1],a).buffer(1.3),xyz[:,i],xyz[:,j])
            if a==0:m&=(y>3.8)&(y<32.2)&(z>173.)
            if a==1:m&=(y>45.3)&(z<229)&(z>176.)&(x>-61)
            if a==2:m&=(z>225.)&(x<-13.)&(y>3.)&(y<42.)&(np.hypot(x+51.,y-34)>11.)
            ok|=m
        ok&=np.linalg.norm(xyz-np.array([-62.41897583,48.15159225,224.62054443]),axis=1)>9.
    return ok
def loads(k,xyz):
    x,y,z=xyz.T
    if k=='face':
        fixed=np.logical_or.reduce([np.hypot(x-u,y-v)<4.6 for u,v in boss])
        free=np.flatnonzero(~np.repeat(fixed,3))
        pts=[eye,(70,66.5),(70,2),(3.6,10),(136.4,10)]
        cases=[(0,0),(0,1),(1,0),(1,1),(2,1),(3,0),(4,0)]+[(a,2)for a in range(5)]
        F0=np.zeros((len(x),3,len(cases)));counts=[int(fixed.sum())]
        for j,(a,d)in enumerate(cases):
            c=pts[a];patch=np.hypot(x-c[0],y-c[1])<(1.6 if d==2 else 2.0)
            assert patch.sum()>3
            F0[patch,d,j]=-1/patch.sum()
            counts.append(int(patch.sum()))
        labels=['face_%s_%s'%t for t in cases]
    else:
        flange=(x>64)&(x<75)&(y>41)&(y<61)&(z>352)&(z<370)
        pivot=(np.hypot(x-43.44,z-360.87)<7.5)&(y< -58.)
        assert min(flange.sum(),pivot.sum())>15
        fixed=np.zeros_like(xyz,dtype=bool);fixed[flange]=1;fixed[pivot,0]=1;fixed[pivot,2]=1
        free=np.flatnonzero(~fixed.ravel())
        cases=[(0,2),(-45,2),(45,2),(0,0),(-45,0),(45,0)]
        F0=np.zeros((len(x),3,len(cases)));counts=[int(flange.sum()),int(pivot.sum())]
        for n,(l,d)in enumerate(cases):
            patch=(x>134.)&(z>339.)&(abs(y-l)<10.)
            assert patch.sum()>4
            F0[patch,d,n]=-1/patch.sum()
            counts.append(int(patch.sum()))
        labels=['bill_%s_%s'%t for t in cases]
    return F0.reshape(xyz.size,-1),free,labels,counts
def prepare(k,m,h):
    if k.startswith('body'):
        p=F.prepare(m,h,k[-1]);xyz=p['nodes'];eyes=[]
        pos=np.array([-62.41897583,48.15159225,224.62054443])
        axis=np.array([.43444290,-.78997520,-.43266447])
        f=np.zeros((len(xyz),3,3));q=np.linalg.norm(xyz-pos,axis=1)<5.5
        for i,v in enumerate((axis,[0,-1,0],[0,0,-1])):f[q,:,i]=np.array(v)/q.sum()
        p['f']=np.column_stack([p['f'],f.reshape(-1,3)])
        p['load_counts'].append(int(q.sum()));p['cases']+=['corner_right5','corner_normal_y','corner_vertical']
        return p
    return basis(m,h,k)
def basis(mesh,dx,k):

    edges=[np.arange(l-1.324*dx,h+2*dx,dx)for l,h in mesh.bounds.T];org=np.array([e[0]for e in edges])
    a=F.grid(mesh,edges)
    lab,n=label(a)
    cnt=np.bincount(lab.ravel())
    inds=np.argwhere(lab==1+cnt[1:].argmax())
    offsets=np.indices((2,2,2)).reshape(3,-1).T
    xyz,idx=np.unique((inds[:,None]+offsets).reshape(-1,3),axis=0,return_inverse=True)
    xyz=org+xyz*dx
    ids=(3*idx.reshape(-1,8,1)+np.arange(3)).reshape(-1,24)
    E=1500.;nu=.34;mu=E/(2*(1+nu));lam=mu*2*nu/(1-2*nu)
    C=np.diag([2*mu]*3+[mu]*3);C[:3,:3]+=lam
    signs=offsets*2-1
    ke=np.zeros((24,24))
    for pt in signs/np.sqrt(3):
        fac=1+signs*pt
        B=np.zeros((6,24))
        for i in range(3):
            j=(i+1)%3;l=(i+2)%3
            B[i,i::3]=signs[:,i]*fac[:,j]*fac[:,l]/(4*dx)
        for i in range(3):
            j=(i+1)%3
            B[i+3,j::3]=B[i,i::3]
            B[i+3,i::3]=B[j,j::3]
        ke+=B.T@C@B*dx**3/8
    f,free,cases,counts=loads(k,xyz)
    return dict(ids=ids,ke=ke,free=free,f=f,dof=xyz.size,nodes=xyz,inds=inds,cells=org+(inds+.5)*dx,dims=a.shape,origin=org,dx=dx,load_counts=counts,cases=cases,omitted=int(a.sum()-len(inds)))
