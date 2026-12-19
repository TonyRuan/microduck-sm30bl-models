"""Free base static support of the articulated 15-axis duck on a rigid plane."""
from pathlib import Path
import hashlib,sys,json
import numpy as np
from scipy.spatial import ConvexHull
from scipy.spatial.transform import Rotation
from scipy.optimize import linprog
D=Path(__file__).resolve().parent
A=D.parents[1]/'agile_hardware'
sys.path.insert(0,str(A))
try:import mujoco as mj
except ImportError:
 sys.path.append('/tmp/microduck-rl-env/lib/python3.12/site-packages')
 import mujoco as mj
import audit
def save(p,info):p.write_text(json.dumps(info,indent=2,default=lambda x:x.tolist(),ensure_ascii=False,allow_nan=False)+'\n')
def digest(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def clouds():
    g=audit.CadGuard()
    skip={'skin/'+s for s in ('eye_ring','camera_blank','lamp_blank')}
    off=[i for i,k in enumerate(g.names) if k in skip]
    g.pairs=g.pairs[~np.isin(g.pairs,off).any(axis=1)]
    parts=[]
    with np.load(audit.R/'fit_42/training/cad_guard/triangles.npz') as arr:
        for i,k in enumerate(g.names):
            if i in off:continue
            leaf=k.split('/')[-1]
            if leaf in audit.files:
                T=np.array(audit.parts[k.replace('skin/','').replace('/','__')]['matrix'])
                p=audit.files[leaf];audit.replace(g,i,p,T)
                points=np.frombuffer(p.read_bytes(),offset=84,dtype=np.dtype([('n','<f4',3),('v','<f4',(3,3)),('attr','<u2')]))['v'].reshape(-1,3)
                pts=np.unique(points,axis=0)@T[:3,:3].T+T[:3,3]
            else:pts=arr[f'v{i}'].astype(float)
            pts=pts[ConvexHull(pts).vertices]
            parts.append((k,pts,g.node[i]))
    return g,parts
class Duck:
    def __init__(s,mods=(),xml=None):
        s.p=Path(xml) if xml else A/'model/full.xml';s.m=m=mj.MjModel.from_xml_path(str(s.p));s.d=d=mj.MjData(m)
        s.weight=-m.body_mass.sum()*m.opt.gravity[2]
        s.g,s.parts=clouds()
        s.joints=[m.joint(i).name for i in range(1,m.njnt)]
        assert s.joints==list(s.g.joint_names) and all(m.actuator(i).name==s.joints[i] for i in range(m.nu))
        assert all(m.body(i+1).name==s.joints[i-1]+'_link' for i in range(1,m.njnt))
        mj.mj_forward(m,d);s.origins=d.xpos[1:].copy()*1e3
        s.extra=[];s.modhash={}
        for q in mods:
            b=m.body(q['body']).id-1
            assert b>=0
            k=q['key']
            if k in [z[0] for z in s.parts]:
                s.parts=[z for z in s.parts if z[0]!=k]
                ix=s.g.names.index(k)
                s.g.pairs=s.g.pairs[~np.any(s.g.pairs==ix,axis=1)]
            if q.get('stl') or q.get('xyz_mm') is not None:
                if q.get('stl'):
                    name=Path(q['stl']);g=s.g
                    s.modhash[k]=digest(name)
                    if k in g.names:
                        ix=g.names.index(k)
                        g.node[ix]=b
                    else:
                        ix=len(g.names)
                        g.names.append(k);g.node=np.r_[g.node,b]
                        g.objects.append(None);g.half=np.vstack([g.half,np.zeros(3)]);g.mid=np.vstack([g.mid,np.zeros(3)])
                    audit.replace(g,ix,name,np.eye(4))
                    live={z[0] for z in s.parts}
                    pairs=[(ix,j) for j,other in enumerate(g.names) if other in live and g.node[j]!=b]
                    g.pairs=np.vstack([g.pairs,np.asarray(pairs,int)])
                    import trimesh
                    v=np.array(trimesh.load_mesh(q['stl']).vertices)
                else:v=np.array(q['xyz_mm'],float)
                if len(v)>4:v=v[ConvexHull(v).vertices]
                s.parts.append((k,v,b))
            if q.get('g'):
                s.extra.append((b,np.array(q['com_mm'],float),q['g']*.001))
                s.weight+=q['g']*.001*(-m.opt.gravity[2])
        s.names=[q[0] for q in s.parts]
        s.node=np.array([q[2] for q in s.parts]);s.clouds=[q[1] for q in s.parts]
        s.group=[]
        for j in range(16):
            ids=np.where(s.node==j)[0];vs=np.vstack([s.clouds[i] for i in ids]);labels=np.concatenate([np.full(len(s.clouds[i]),i) for i in ids])
            h=ConvexHull(vs).vertices;s.group.append((vs[h],labels[h]))
        s.ctrl_limits=m.actuator_forcerange[:,1]
    def pose(s,k=(-10,-20,4),n=0,h=0,b=0):
        m,d=s.m,s.d
        q=np.deg2rad([0,0,*k,n,h,0,0,b,0,0,*[-x for x in k]])
        assert np.all(q>=m.jnt_range[1:,0]-1e-7) and np.all(q<=m.jnt_range[1:,1]+1e-7)
        mj.mj_resetData(m,d);d.qpos[7:]=q;mj.mj_forward(m,d)
        s.q=q;s.com=d.subtree_com[0]*1000
        s.R=d.xmat[1:].reshape(-1,3,3).copy();s.t=d.xpos[1:].copy()*1e3-np.einsum('ijk,ik->ij',s.R,s.origins)
        for j,v,kg in s.extra:
            s.com=s.com+kg*(-m.opt.gravity[2])*(s.transform(v,j)-d.subtree_com[0]*1000)/s.weight
    def transform(s,vs,j):return vs@s.R[j].T+s.t[j]
    def pts(s,k):
        i=s.names.index(k);return s.transform(s.clouds[i],s.node[i])
    def anchors(s,tips=None):
        vs=np.vstack([s.transform(v,j) for j,(v,i) in enumerate(s.group)])
        labels=np.concatenate([i for v,i in s.group])
        if tips is not None:
            vs=np.vstack([vs,s.transform(np.asarray(tips),9)])
            labels=np.r_[labels,[-1]*len(tips)]
        hull=ConvexHull(vs)
        ix=np.where((hull.equations[:,0]>.75)&(abs(hull.equations[:,1])<.22))[0]
        tri=vs[hull.simplices[ix]]
        e1=tri[:,1]-tri[:,0];e2=tri[:,2]-tri[:,0]
        normal=hull.equations[ix,:3]
        abc=np.linalg.solve(np.stack([e1,e2,normal],axis=2),(s.com-tri[:,0])[:,:,None])[:,:,0]
        bary=np.column_stack([1-abc[:,0]-abc[:,1],abc[:,:2]])
        ok=np.where(bary.min(1)>-1e-8)[0]
        for i in ok:
            ids=labels[hull.simplices[ix[i]]]
            yield normal[i],tri[i],ids,bary[i]
    def loads(s,row,tips=None):
        n,loc,idx,bary=row
        m,d=s.m,s.d
        names=[s.names[i] if i>=0 else 'tip' for i in idx];nodes=np.array([s.node[i] if i>=0 else 9 for i in idx])
        forces=s.weight*bary
        # Rotate whole robot so -n is upwards and all three points have z=0.
        rot=Rotation.align_vectors(np.array([[0.,0.,-1.]]),n[None])[0]
        R=rot.as_matrix()
        offset=-R@loc[0]
        mj.mj_resetData(m,d)
        d.qpos[:3]=(R@np.array([0.,0.,180.])+offset)*.001;d.qpos[3:7]=np.roll(rot.as_quat(),1);d.qpos[7:]=s.q
        mj.mj_forward(m,d)
        world=loc@R.T+offset
        assert max(abs(world[:,2]))<1e-6
        foot=np.zeros(m.nv);jac=[]
        for x,j,F in zip(world,nodes,forces):
            J=np.zeros((3,m.nv))
            mj.mj_jac(m,d,J,None,x*.001,int(j+1))
            jac.append(J);foot+=J[2]*F
        bias=d.qfrc_bias-d.qfrc_spring
        for j,v,kg in s.extra:
            J=np.zeros((3,m.nv));x=R@s.transform(v,j)+offset
            mj.mj_jac(m,d,J,None,x*.001,int(j+1));bias+=J[2]*kg*(-m.opt.gravity[2])
        s.offset=offset;s.rot=R;s.bias=bias.copy()
        tor=bias-foot
        assert max(abs(tor[:6]))<1e-7
        angle=np.degrees(np.arctan2(n[0],-n[2]))
        scan={}
        for name in ['skin/head_L','skin/head_R','skin/face','skin/lower_bill','head_carrier']:
            pts=s.pts(name);v=pts@n
            scan[name]=dict(gap_mm=float(loc[0]@n-max(v)),point_mm=pts[np.argmax(v)])
        headmask=(nodes>=6)&(nodes<=10)
        headF=sum(forces[headmask])
        headjac=np.sum(np.array(jac)[headmask,2,11:16]*forces[headmask,None],axis=0)/headF if headF>.0001 else np.zeros(5)
        caps=[]
        for i,a in enumerate(headjac):
            if abs(a)<1e-8:continue
            caps.append(((bias[11+i]+np.sign(a)*s.ctrl_limits[5+i])/a,s.joints[5+i]))
        return dict(contact=names,nodes=nodes,normal=n,body_pitch_deg=angle,side_deg=np.degrees(np.arcsin(n[1])),points_mm=loc,com_mm=s.com,force_N=forces,head_total_N=headF,
                    face_support_clearance=scan,joint_Nm=tor[6:],neck_bias_Nm=bias[11:16],neck_contact_arm_m=headjac,neck_bound_N_and_axis=min(caps) if caps else None,
                    root_max_residual=float(max(abs(tor[:6]))),pose_qpos=d.qpos.copy(),peak_nm=max(abs(tor[6:])),peak_axis=s.joints[np.argmax(abs(tor[6:]))])
if __name__=='__main__':
    d=Duck();print('ready',d.weight,len(d.parts),flush=True)
    for n,h in [(0,0),(0,15),(0,-15),(-10,0),(-25,0),(-30,-15),(10,0),(15,25)]:
        d.pose(n=n,h=h)
        for row in d.anchors():
            r=d.loads(row)
            print(n,h,' '.join(r['contact']),np.round(r['force_N'],1),round(r['body_pitch_deg'],1),round(r['side_deg'],1),np.round(r['joint_Nm'][5:10],2),round(r['peak_nm'],2),list(np.round([v['gap_mm'] for v in r['face_support_clearance'].values()],1)),len(d.g.contacts(d.q)),flush=True)

def balance(s,report,tol_mm=.05,mus=(0.,.3,.6),split=False):
    """Minimize the maximum absolute holding torque, allowing a small compliant contact band."""
    R=s.rot;d=s.d;m=s.m
    allp=[];allnames=[];allnodes=[]
    for i,v in enumerate(s.clouds):
        j=s.node[i]
        pts=s.transform(v,j)@R.T+s.offset
        assert pts[:,2].min()>-1e-5
        sl=pts[pts[:,2]<tol_mm]
        if not len(sl):continue
        if len(sl)>=4:
            try:sl=sl[ConvexHull(sl[:,:2]).vertices]
            except Exception:pass
        for v in sl:
            allp.append(v.copy());allnames.append(s.names[i]);allnodes.append(j)
    xyz=np.array(allp);xyz[:,2]=0.
    jac=[]
    for x,j in zip(xyz,allnodes):
        J=np.zeros((3,m.nv))
        mj.mj_jac(m,d,J,None,x*.001,int(j+1));jac.append(J)
    rows=[]
    for mu in mus:
        theta=np.arange(16)*np.pi/8 if mu else np.zeros(1)
        rays=np.stack([mu*np.cos(theta),mu*np.sin(theta),np.ones_like(theta)],axis=1)
        B=np.reshape(rays@np.stack(jac),(-1,m.nv)).T
        N=B.shape[1];obj=np.r_[np.zeros(N),1.]
        eq=np.column_stack([B[:6],np.zeros(6)])
        le=np.column_stack([np.vstack([B[6:],-B[6:]]),-np.ones(30)])
        rhs=np.r_[s.bias[6:],-s.bias[6:]]
        if split:
            for key in ['guard','belly','foot']:
                mask=np.array([key==name or (key=='foot' and name.endswith('_foot')) for name in allnames])
                if not np.any(mask):continue
                left=mask & (((np.array(allp)-s.offset)@R)[:,1]>0)
                for child in (left,mask&~left):
                    v=np.repeat(.4*mask-child.astype(float),len(rays))
                    le=np.vstack([le,np.r_[v,0.]])
                    rhs=np.r_[rhs,0.]
        sol=linprog(obj,A_ub=le,b_ub=rhs,A_eq=eq,b_eq=s.bias[:6],bounds=(0,None),method='highs')
        if split and not sol.success:
            rows.append(dict(mu=mu,min_peak_nm=None,contacts=[]))
            continue
        assert sol.success,sol.message
        tor=s.bias-B@sol.x[:-1]
        assert max(abs(tor[:6]))<1e-6
        forces=sol.x[:-1].reshape(len(xyz),-1)@rays
        contacts=[]
        for i,F in enumerate(forces):
            if F[2]>1e-6:contacts.append(dict(name=allnames[i],xyz_mm=xyz[i],force_N=F))
        rows.append(dict(mu=mu,min_peak_nm=sol.fun,peak_axis=s.joints[np.argmax(np.abs(tor[6:]))],
                         joint_Nm=tor[6:],contacts=contacts,root_residual=float(max(abs(tor[:6])))))
    return dict(tol_mm=tol_mm,point_count=len(allnames),results=rows)
def pads(x=147,z=320,y=87,r=8,g=0,centroid=None):
    return [dict(key='pads',body='head_roll_link',xyz_mm=[[x+r*np.sin(a),b,z-r*np.cos(a)] for a in np.deg2rad(np.arange(0,360,.25)) for b in (-y,y)],g=g,com_mm=centroid)]
def evaluate(d,k=(-10,-20,4),n=0,h=0,b=0):
    d.pose(k,n,h,b)
    cases=[]
    hits=d.g.contacts(d.q)
    for row in d.anchors():
        a=d.loads(row)
        a['baseline_cad_hits']=hits
        a['paired']=balance(d,a,.05,(0.,.3),split=True)
        a['equilibrium_exact']=balance(d,a,.00001,(0.,.3))
        a['equilibrium_compliant']=balance(d,a,.05,(0.,.1,.3,.6))
        cases.append(a)
    return cases
