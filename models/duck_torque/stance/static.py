"""Bilateral static stance and reach audit. Does not run the walking controller."""
from guard import ROOT,TRAIN,CadGuard,FitGuard
from pathlib import Path
import json, csv, hashlib
import numpy as np
import mujoco as mj

D=Path(__file__).resolve().parent
def load(path):return json.loads(path.read_text())
def digest(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def dump(p,v):p.write_text(json.dumps(v,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
sides=('left','right')
def xspan(poly,y):
    p=np.asarray(poly)
    a,b=p,np.roll(p,-1,axis=0)
    mask=(a[:,1]>y)!=(b[:,1]>y)
    a,b=a[mask],b[mask]
    x=a[:,0]+(b[:,0]-a[:,0])*(y-a[:,1])/(b[:,1]-a[:,1])
    return min(x),max(x)
class Audit:
    def __init__(self,label):
        src=ROOT/'weight_review/evaluation'/(label+'.xml')
        m=self.m=mj.MjModel.from_xml_path(str(src))
        d=self.d=mj.MjData(m)
        self.key=m.key('stand').id
        mj.mj_resetDataKeyframe(m,d,self.key)
        mj.mj_forward(m,d)
        self.control=m.actuator_trnid[:,0]
        self.q=m.jnt_qposadr[self.control]
        self.v=m.jnt_dofadr[self.control]
        self.feet=[m.site(s+'_sole').id for s in sides]
        self.pos=d.site_xpos[self.feet].copy()
        self.rot=d.site_xmat[self.feet].copy()
        self.cop_y=np.array(load(TRAIN/'results/static_loads.json')['cop_mm'])[:,1]*.001
        self.name=[m.actuator(i).name for i in range(m.nu)]
        self.guard=FitGuard() if label=='baseline' else CadGuard()
        assert self.name==list(self.guard.joint_names)
        self.box=np.deg2rad([load(TRAIN/'model/walk_limits_deg.json')[k] for k in self.name])
        self.cfg=load(TRAIN/'model/parameters.json')
        self.meta=dict(label=label,scene=str(src.relative_to(ROOT)),sha256=digest(src),mass_kg=m.body_mass.sum(),
                       joints=self.name,cop_y_mm=(self.cop_y*1000).tolist(),soles_mm=(self.pos*1000).tolist())
        self.contact_span=[]
        for s,y in zip(sides,self.cop_y):
            xy=np.array(self.cfg['sole'][s]['cad_support_polygon_mm'])
            xlo,xhi=xspan(xy,y*1e3)
            self.contact_span.append((xlo,xhi))
        self.meta['cop_x_support_mm']=self.contact_span
        assert np.allclose(m.opt.gravity,[0.,0.,-9.80665])
        assert np.allclose(self.pos[:,2],0.,atol=1.e-8)
    def measure(self,h,k,n=0,p=0):
        m,d=self.m,self.d
        mj.mj_resetDataKeyframe(m,d,self.key)
        # Opposite signs in the model; the ankle compensates hip and knee pitch.
        a=14-h+k
        d.qpos[self.q[[2,3,4,5,6,12,13,14]]]=np.deg2rad([h,k,a,n,p,-h,-k,-a])
        mj.mj_forward(m,d)
        d.qpos[:3]+=self.pos[0]-d.site_xpos[self.feet[0]]
        mj.mj_forward(m,d)
        dx=float(np.max(np.abs(d.site_xpos[self.feet]-self.pos)))
        dr=float(np.max(np.abs(d.site_xmat[self.feet]-self.rot)))
        assert dx<1.e-8 and dr<1.e-8
        c=d.subtree_com[m.body('torso').id].copy()
        L=(c[1]-self.cop_y[1])/(self.cop_y[0]-self.cop_y[1])
        assert 0<L<1
        contact=np.zeros(m.nv)
        arms=[]
        loads=[]
        check=[]
        for s,y,r in zip(sides,self.cop_y,[L,1-L]):
            xy=np.array([c[0],y,0.])
            force=-r*m.body_mass.sum()*m.opt.gravity
            mj.mj_applyFT(m,d,force,np.zeros(3),xy,m.body(s+'_ankle_link').id,contact)
            j=m.joint(s+'_knee').id
            arm=np.cross(xy-d.xanchor[j],force)@d.xaxis[j]/force[2]
            arms.append(abs(arm)*1000)
            loads.append(force[2])
            check.append((m.jnt_dofadr[j],force[2]*arm))
        for v,t in check:assert abs(contact[v]-t)<1.e-9
        residual=d.qfrc_bias-contact-d.qfrc_spring
        assert max(abs(residual[:6]))<1.e-9
        tau=residual[self.v]
        desired=d.qpos[self.q]
        ctrl=desired+np.round(tau,5)/m.actuator_gainprm[:,0]
        assert (ctrl>m.actuator_ctrlrange[:,0]).all() and (ctrl<m.actuator_ctrlrange[:,1]).all()
        assert (abs(tau)<m.actuator_forcerange[:,1]).all()
        assert (desired>=m.jnt_range[self.control,0]-1e-8).all() and (desired<=m.jnt_range[self.control,1]+1e-8).all()
        if (h,k,n,p)==(0,0,0,0):
            np.testing.assert_allclose(ctrl,m.key_ctrl[self.key],atol=1e-7)
        margin=np.rad2deg(np.minimum(desired-self.box[:,0],self.box[:,1]-desired))
        collisions=[(m.geom(int(x.geom[0])).name,m.geom(int(x.geom[1])).name) for x in d.contact if m.geom('ground').id not in x.geom]
        cad=self.guard.contacts(desired)
        lo,hi=np.array(self.contact_span).T
        cop_x_margin=min(c[0]*1e3-max(lo),min(hi)-c[0]*1e3)
        assert cop_x_margin>0
        legx=[d.xanchor[m.joint('left_'+i).id][[0,2]] for i in ('hip_pitch','knee','ankle')]
        u,w=np.diff(legx,axis=0)
        # Sagittal bend measured on projected hip/knee/ankle axes, independent of servo zero.
        bend=np.rad2deg(np.arccos(np.clip(np.dot(u,w)/np.linalg.norm(u)/np.linalg.norm(w),-1,1)))
        return dict(left_hka_deg=[h,k,a],neck_head_deg=[n,p],anatomical_bend_deg=bend,com_mm=(1000*c).tolist(),
                    base_offset_mm=((d.qpos[:3]-m.key_qpos[self.key,:3])*1000).tolist(),
                    arm_mm=arms,sole_load_N=loads,cop_x_margin_mm=cop_x_margin,sole_error_m=dx,
                    sole_rotation_matrix_error=dr,root_max_residual=float(np.max(abs(residual[:6]))),
                    tau_Nm=tau.tolist(),avg_knee_Nm=np.mean(abs(tau[[3,13]])),peak_abs_Nm=max(abs(tau)),
                    max_joint=self.name[np.argmax(abs(tau))],qpos=d.qpos.tolist(),ctrl_rad=ctrl.tolist(),
                    outside_original_walk_box=[self.name[i] for i in np.where(margin<-.0001)[0]],
                    narrowest_old_pitch_margin_deg=min(margin[[2,3,4,12,13,14]]),
                    proxy_hits=collisions,cad_hits=cad)
def main():
    rows={}
    for label in ('baseline','one_face_keep_hips'):
        a=Audit(label)
        cases={}
        for f in range(-5,16):
            cases['stand'+str(f)]=a.measure(-f,-2*f)
        for name,candidate in [('knee_only',(0,-6)), ('hip_only',(-3,0)), ('hip_x',(-8,-8)), ('straight_x',(-10,-12)),
             ('neck_forward',(0,0,-4,0)),('neck_back',(0,0,4,0)),('gaze_forward',(0,0,-4,-4)),('gaze_back',(0,0,4,4)),
             ('stand2_gaze',(-2,-4,2,2)),('stand6_gaze',(-6,-12,2,2)),('stand6_back',(-6,-12,2,0)),
             ('stand6_forward',(-6,-12,-2,0)),('stand10_forward',(-10,-20,-2,0))]:
            cases[name]=a.measure(*candidate)
        if label=='one_face_keep_hips':
            for f in np.arange(.25,14.1,.25):
                if f%1:cases[f'stand{f}']=a.measure(-f,-2*f)
        rows[label]=dict(**a.meta,poses=cases)
        print(label,len(cases),sum(bool(k['cad_hits'] or k['proxy_hits']) for k in cases.values()))
    dump(D/'static.json',rows)
    with (D/'static.csv').open('w',encoding='utf-8-sig',newline='') as f:
        w=csv.writer(f)
        w.writerow('模型 姿态 左髋俯仰° 左膝° 左踝° 颈俯仰° 头俯仰° 矢状面夹角偏离伸直° 躯干抬高mm 质心Xmm 质心Zmm 足底前后余量mm 左膝力臂mm 平均膝Nm 左膝Nm 右膝Nm 左髋横滚Nm 左髋俯仰Nm 左踝Nm 颈俯仰Nm 最大轴 最大静态Nm 原步行范围内 CAD与碰撞代理相交数'.split())
        for label,record in rows.items():
            for name,r in record['poses'].items():
                v=[*r['left_hka_deg'],*r['neck_head_deg'],r['anatomical_bend_deg'],r['base_offset_mm'][2],r['com_mm'][0],r['com_mm'][2],
                   r['cop_x_margin_mm'],r['arm_mm'][0],r['avg_knee_Nm'],*abs(np.array(r['tau_Nm'])[[3,13,1,2,4,5]])]
                w.writerow([label,name,*np.round(v,5),r['max_joint'],round(r['peak_abs_Nm'],5),'否' if r['outside_original_walk_box'] else '是',len(r['cad_hits'])+len(r['proxy_hits'])])
if __name__=='__main__':main()
