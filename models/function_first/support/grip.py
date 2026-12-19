from with_guard import *
import trimesh
def grip(added=False):
    duck=Duck(bracket if added else ())
    m,d=duck.m,duck.d
    mj.mj_resetDataKeyframe(m,d,m.key('stand').id)
    d.qpos[m.jnt_qposadr[m.joint('mouth').id]]=np.deg2rad(15)
    mj.mj_forward(m,d)
    pose=d.qpos.copy()
    R=d.xmat[1:].reshape(-1,3,3).copy()
    off=d.xpos[1:]-np.einsum('ijk,ik->ij',R,duck.origins*.001)
    bias=d.qfrc_bias-d.qfrc_spring
    com=d.subtree_com[0]*m.body_mass.sum()
    for j,v,kg in duck.extra:
        pt=R[j]@(v*.001)+off[j]
        com+=kg*pt
        J=np.zeros((3,m.nv));mj.mj_jac(m,d,J,None,pt,int(j+1));bias+=J[2]*kg*(-m.opt.gravity[2])
    spec=[]
    for y in (-8,8):
        for upper in (True,False):
            part=('head_R' if y<0 else 'head_L') if upper else 'lower_bill'
            path=B/'cad/head_R.stl' if part=='head_R' and added else A/'head/cad'/f'{part}.stl'
            raw=trimesh.load_mesh(path)
            j=9 if upper else 10
            verts=((raw.vertices*.001)@R[j].T+off[j]-off[9])@R[9]*1000
            raw.vertices=verts
            pos,_,tri=raw.ray.intersects_location([[110,y,280]],[[0,0,1]])
            i=np.argmin(pos[:,2]) if upper else np.argmax(pos[:,2])
            world=R[9]@(pos[i]*.001)+off[9]
            spec.append(dict(part=part,j=j,pt_mm=pos[i],in_normal=-R[9]@raw.face_normals[tri[i]],xyz_m=world,sign=1 if upper else -1))
    obj=np.mean([z['xyz_m'] for z in spec],axis=0)
    loads=[]
    for grams,clamp in [(0,0),(0,3),(30,3),(100,3),(30,6)]:
        ext=np.zeros(m.nv)
        kg=grams*.001
        pts=[]
        for rec in spec:
            f=clamp*.5*rec['sign']*R[9][:,2]+m.opt.gravity*kg/4
            j=rec['j']
            mj.mj_applyFT(m,d,f,np.zeros(3),rec['xyz_m'],j+1,ext)
            N=f@rec['in_normal']
            mu=np.linalg.norm(f-N*rec['in_normal'])/N if N>0 else None
            pts.append(dict(force_N=f,normal_force_N=N,required_mu=mu))
        c=(com+obj*kg)/(duck.weight/(-m.opt.gravity[2])+kg)
        ys=np.array([d.site(s+'_sole').xpos[1] for s in ['left','right']])
        frac=(c[1]-ys[1])/(ys[0]-ys[1])
        for s,y,p in zip(['left','right'],ys,[frac,1-frac]):
            pos=np.array([c[0],y,0.])
            mj.mj_applyFT(m,d,np.array([0.,0.,p*(duck.weight-kg*m.opt.gravity[2])]),np.zeros(3),pos,m.body(s+'_ankle_link').id,ext)
        tor=bias-ext
        assert max(abs(tor[:6]))<1e-7
        loads.append(dict(object_g=grams,force_per_jaw_N=clamp,contact_forces=pts,torque_Nm=tor[6:],peak=max(abs(tor[6:])),total_com_m=c,root_residual=max(abs(tor[:6]))))
        print(added,grams,clamp,np.round(tor[11:16],4),[round(p['required_mu'],3) if p['required_mu'] is not None else '-' for p in pts],flush=True)
    return dict(contacts=spec,qpos=pose,cad_hits=duck.g.contacts(d.qpos[7:]),joints=duck.joints,loads=loads,open_mm=[spec[i]['pt_mm'][2]-spec[i+1]['pt_mm'][2] for i in (0,2)])
if __name__=='__main__':save(D/'grip.json',dict(stock=grip(),guard=grip(True)))
