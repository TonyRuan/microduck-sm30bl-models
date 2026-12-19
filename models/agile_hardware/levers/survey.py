"""MuJoCo static two-sole equilibrium & immovable foot attachment screen."""
import numpy as np
import mujoco as mj
from pathlib import Path
import json,sys,hashlib
D=Path(__file__).resolve().parent
ROOT=D.parents[1]
TRAIN=ROOT/'fit_42/training'
sys.path.insert(0,str(TRAIN))
from cad_guard import CadGuard
sign=np.array([1.,-1.])
sides=['left','right']
def settle(m,ctrl):
    d=mj.MjData(m);mj.mj_resetDataKeyframe(m,d,m.key('stand').id);d.ctrl[:]=ctrl
    start=d.qpos.copy()
    g=m.geom('ground').id
    roles={i:j for i in range(m.ngeom) for j,s in enumerate(sides) if m.geom(i).name.startswith(s+'_sole_')}
    w=np.zeros(6);roll=[np.flatnonzero(m.actuator_trnid[:,0]==m.joint(s+'_hip_roll').id)[0] for s in sides]
    mj.mj_step(m,d,nstep=750)
    rows=[]
    for sample in range(25):
        mj.mj_step(m,d,nstep=10)
        cop=np.zeros(2);F=np.zeros((2,3))
        for i,x in enumerate(d.contact):
            if g not in x.geom:continue
            assert x.geom1==g
            si=roles[x.geom2]
            mj.mj_contactForce(m,d,i,w)
            force=x.frame.reshape(3,3).T@w[:3]
            F[si]+=force;cop[si]+=force[2]*x.pos[1]
        assert min(F[:,2])>1
        rows.append(np.r_[cop/F[:,2]*1000,d.actuator_force[roll],F[:,1],F[:,2]])
    av=np.mean(rows,axis=0)
    return dict(measured_cop_y_mm=av[:2],roll_Nm=av[2:4],lateral_N=av[4:6],vertical_N=av[6:],max_cop_range_mm=max(np.ptp(rows,axis=0)[:2]),base_displacement_mm=np.linalg.norm(d.qpos[:3]-start[:3])*1000,ctrl_offset_vs_stand_rad=ctrl-m.key('stand').ctrl)
def test_xml(name):
    p=D.parent/'model'/f'{name}.xml'
    m=mj.MjModel.from_xml_path(str(p))
    d=mj.MjData(m);mj.mj_resetDataKeyframe(m,d,m.key('stand').id);mj.mj_forward(m,d)
    c=d.subtree_com[0]
    weight=-m.body_mass.sum()*m.opt.gravity[2]
    geoms=[[i for i in range(m.ngeom) if m.geom(i).name.startswith(s+'_sole_')] for s in sides]
    y0=sign*np.array([d.site(s+'_sole').xpos[1] for s in sides])
    edges=[]
    for side,sgn,ids in zip(sides,sign,geoms):
        xy=d.geom_xpos[ids,:2].copy()
        xy[:,1]*=sgn
        assert max(abs(d.geom_xpos[ids,2]-m.geom_size[ids,0]))<1e-6
        # Intersect the actual MJCF support point hull with x = x_COM.
        l=xy[xy[:,0]<c[0]];r=xy[xy[:,0]>c[0]]
        lam=(c[0]-l[:,None,0])/(r[None,:,0]-l[:,None,0])
        y=l[:,None,1]*(1-lam)+r[None,:,1]*lam
        edges.append([y.min(),y.max()])
    edge=np.asarray(edges)
    axes=[d.joint(s+'_hip_roll').xaxis for s in sides]
    hip=sign*np.array([d.joint(s+'_hip_roll').xanchor[1] for s in sides])
    rows=[]
    for shift_mm in (0,5,10,15,20,25):
        mag=y0-shift_mm*.001; y=sign*mag
        frac=(c[1]-y[1])/(y[0]-y[1])
        f=weight*np.array([frac,1-frac])
        ext=np.zeros(m.nv)
        for s,load,yy in zip(sides,f,y):
            mj.mj_applyFT(m,d,np.array([0.,0.,load]),np.zeros(3),np.array([c[0],yy,0.]),m.body(s+'_ankle_link').id,ext)
        tau=d.qfrc_bias-ext-d.qfrc_spring
        assert max(abs(tau[:6]))<1e-7
        vals=lambda j:np.array([tau[m.jnt_dofadr[m.joint(s+'_'+j).id]] for s in sides])
        idx=m.actuator_trnid[:,0]
        ctrl=d.qpos[m.jnt_qposadr[idx]]+tau[m.jnt_dofadr[idx]]/m.actuator_gainprm[:,0]
        assert np.all(ctrl>m.actuator_ctrlrange[:,0]) and np.all(ctrl<m.actuator_ctrlrange[:,1])
        if shift_mm==0:assert np.max(abs(d.ctrl-ctrl))<1e-6
        dyn=settle(m,ctrl)
        rows.append(dict(dynamic=dyn,shift_mm=shift_mm,cop_y_mm=y*1000,arm_mm=(mag-hip)*1000,inside_margin_y_mm=(mag-edge[:,0])*1000,force_N=f,roll_Nm=vals('hip_roll'),knee_Nm=vals('knee'),ankle_Nm=vals('ankle'),hip_pitch_Nm=vals('hip_pitch'),root_residual_max=max(abs(tau[:6]))))
    return dict(xml_sha256=hashlib.sha256(p.read_bytes()).hexdigest(),kg=m.body_mass.sum(),com_mm=c*1000,hip_roll_abs_y_mm=hip*1000,axis=axes,abs_cop_bounds_at_com_mm=edge*1000,loads=rows)
def collisions():
    g=CadGuard();f=g.fcl
    records=[]
    for i,s in enumerate(sides):
        foot=g.objects[g.names.index('skin/'+s+'_foot')]
        others=[(n.split('/')[-1],obj) for n,obj in zip(g.names,g.objects) if n.startswith(s+'_ankle/') or n==s+'_shin']
        for sh in (0,.5,1,2,5,10,15,20):
            foot.setTransform(f.Transform(np.eye(3),np.array([0.,-sign[i]*sh,0.])))
            hits=[n for n,o in others if f.collide(foot,o,g.request,f.CollisionResult())]
            records.append(dict(side=s,inward_shift_mm=sh,intersect_or_touch=hits))
    return records
def save():
    r={k:test_xml(k) for k in ('full','pod')}
    r['original_foot_shift_test']=collisions()
    (D/'survey.json').write_text(json.dumps(r,indent=2,default=lambda x:x.tolist())+'\n')
    for name in ('full','pod'):
        a=r[name]
        print(name,a['kg'],a['abs_cop_bounds_at_com_mm'])
        for row in a['loads']:print(row['shift_mm'],np.round(row['inside_margin_y_mm'],2),np.round(row['roll_Nm'],3),np.round(row['knee_Nm'],3))
    print(*r['original_foot_shift_test'][:8],sep='\n')
if __name__=='__main__':save()
