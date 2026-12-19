"""Quasi-static bilateral poses and gentle timed motions, evaluated outside the training package."""
from pathlib import Path
import json,sys
import numpy as np
import mujoco as mj
D=Path(__file__).resolve().parent
T=D.parent/'training'
sys.path.insert(0,str(T))
from cad_guard import CadGuard
read=lambda f:json.loads(f.read_text())
cfg=read(T/'model/parameters.json')
limits=read(T/'model/walk_limits_deg.json')
nom=read(T/'results/static_loads.json')
m=mj.MjModel.from_xml_path(str(T/'model/scene.xml'))
d=mj.MjData(m)
names=cfg['joint_order']
j=m.actuator_trnid[:,0]; addr=m.jnt_qposadr[j]; dof=m.jnt_dofadr[j]
cap=m.actuator_forcerange[:,1]
key=m.key('stand').id
mj.mj_resetDataKeyframe(m,d,key); mj.mj_forward(m,d)
sides=('left','right')
sole=[m.site(s+'_sole').id for s in sides]
p0=d.site_xpos[sole].copy(); rot0=d.site_xmat[sole].copy()
base=d.qpos.copy(); y=np.array(nom['cop_mm'])[:,1]*.001
walk=np.radians([limits[k] for k in names])
guard=CadGuard()
assert tuple(names)==guard.joint_names==tuple(m.joint(i).name for i in j)
def pose(hip=0,knee=0,pitch=0,yaw=0,lean=14):
    d.qpos[:]=base
    if lean!=14:
        angle=np.radians(-lean)/2
        d.qpos[3:7]=[np.cos(angle),0.,np.sin(angle),0.]
        d.qpos[addr[4]]=np.radians(lean)
        d.qpos[addr[14]]=np.radians(-lean)
    a=np.radians([hip,knee,knee-hip])
    d.qpos[addr[2:5]]+=a
    d.qpos[addr[12:15]]-=a
    d.qpos[addr[6:8]]=np.radians([pitch,yaw])
    mj.mj_forward(m,d)
    d.qpos[:3]+=p0[0]-d.site_xpos[sole[0]]
    mj.mj_forward(m,d)
    assert np.max(abs(d.site_xpos[sole]-p0))<1e-9 and np.max(abs(d.site_xmat[sole]-rot0))<1e-9
    center=d.subtree_com[m.body('torso').id]
    left=(center[1]-y[1])/(y[0]-y[1])
    fits=0<left<1
    contact=np.zeros(m.nv)
    for s,cy,f in zip(sides,y,(left,1-left)):
        verts=np.array(cfg['sole'][s]['cad_support_polygon_mm'])*.001
        point=np.array([center[0],cy,0.])
        line=np.roll(verts,-1,axis=0)-verts
        r=point[:2]-verts
        cross=line[:,0]*r[:,1]-line[:,1]*r[:,0]
        if cross.min()<-1.e-9 and cross.max()>1.e-9:fits=False
        force=-m.opt.gravity*f*m.body_mass.sum()
        mj.mj_applyFT(m,d,force,np.zeros(3),point,m.body(s+'_ankle_link').id,contact)
    tau=(d.qfrc_bias-contact)[dof]
    q=d.qpos[addr]
    control=q+tau/m.actuator_gainprm[:,0]
    valid=lambda x,box:bool(np.all((x>=box[:,0]-1.e-9)&(x<=box[:,1]+1.e-9)))
    return dict(target_deg=np.degrees(q).round(5).tolist(),root_delta_mm=((d.qpos[:3]-base[:3])*1000).round(3).tolist(),
        com_mm=(center*1000).round(3).tolist(),support_polygon=bool(fits),hold_Nm=tau.round(6).tolist(),peak_axis=names[np.argmax(abs(tau))],
        within_torque=bool(np.all(abs(tau)<cap)),within_joint_boxes=valid(q,m.jnt_range[j]),within_walk_box=valid(q,walk),
        ctrl_in_range=valid(control,m.actuator_ctrlrange),cad_hit=guard.contacts(q),control_rad=control.tolist())
if __name__=='__main__':
    results={'order':names,'torque_cap_Nm':cap.tolist(),'cases':{}}
    for name,inputs in [('bend',[(k/2,k,0,0) for k in range(-8,41)]),('nod',[(0,0,i,0) for i in range(-15,16)]),('pan',[(0,0,0,i) for i in range(-8,9)])]:
        rows=[pose(*args) for args in inputs]
        results['cases'][name]=rows
        for inp,r in zip(inputs,rows):
            if (name=='bend' and inp[1] in (-8,-4,0,4,10,12,16,20,24,28,32,36,40)) or (name=='nod' and inp[2]%5==0) or (name=='pan' and abs(inp[3]) in (3,8)):
                print(name,inp,r['root_delta_mm'],np.round(np.array(r['hold_Nm'])[[3,13,5,6]],3),r['peak_axis'],r['support_polygon'],r['within_walk_box'],r['cad_hit'][:1])
    assert np.max(abs(np.array(pose()['hold_Nm'])-np.array([nom['hold_Nm'][k] for k in names])))<1.e-5
    (D/'poses.json').write_text(json.dumps(results,indent=2)+'\n')
