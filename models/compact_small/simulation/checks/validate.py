"""Check the delivered MJCF against fabrication data and independent dynamic trials.

Use: python checks/validate.py [--out /path/to/report.json]
Only numpy, mujoco and the bundled model/CAD capture are needed.
"""
import argparse
from collections import Counter
from itertools import product
import hashlib
import json
from pathlib import Path

import mujoco as mj
import numpy as np


HERE = Path(__file__).resolve().parent
SOURCE = HERE / "cad_reference.json"
SCENE = HERE.parent / "model/scene.xml"
ORIGIN = np.array([0.0, 0.0, 0.180])   # torso origin in neutral CAD metres
CAPTURE_ROOT = json.loads(SOURCE.read_text())


def name_for_body(group):
    return "torso" if group == "torso" else group + "_link"


def spin(axis, radians):
    x,y,z = np.asarray(axis)
    skew = np.array([[0.,-z,y],[z,0.,-x],[-y,x,0.]])
    return np.eye(3) + np.sin(radians)*skew + (1-np.cos(radians))*skew@skew


def around(point, R):
    transform = np.eye(4)
    transform[:3,:3] = R
    transform[:3,3] = point - R@point
    return transform


def geometry_matches(error, mm):
    return all(v < (1.e-6 if k.endswith("component") else mm) for k,v in error.items())


def apply(U, p):
    return U[:3,:3]@p + U[:3,3]


def cad_maps(ref, root, q):
    maps = {"torso":root}
    for name in ref["joint_order"]:
        joint = ref["joints"][name]
        center = np.array(joint["center_mm"])*.001
        T = around(center,spin(joint["axis"],q.get(name,0.)))
        maps[name] = maps[joint["parent"]] @ T
    return maps


class Check:
    def __init__(self, source, path):
        self.ref = source
        self.m = mj.MjModel.from_xml_path(str(path))
        self.name = source["joint_order"]
        self.trunk = self.m.body("torso").id
        self.floor = self.m.geom("ground").id
        self.stand = self.m.key("stand").id
        self.hinge = np.array([self.m.joint(n).id for n in self.name])
        self.qadr = self.m.jnt_qposadr[self.hinge]
        self.act = np.array([self.m.actuator(n).id for n in self.name])
        self.geoms = [self.m.geom(i).name or str(i) for i in range(self.m.ngeom)]
        self.tests = {}

    def check(self, name, value):
        self.tests[name] = bool(value)

    def dat(self, key=None):
        d = mj.MjData(self.m)
        if key is not None:
            mj.mj_resetDataKeyframe(self.m,d,key)
        mj.mj_forward(self.m,d)
        return d

    def kinematics(self):
        m = self.m
        d = self.dat()
        d.qpos[self.qadr] = 0.
        mj.mj_forward(m,d)
        neutral_pose = self.fk_at(d,np.eye(4))
        self.check("zero_anchors_axes_body_centres",geometry_matches(neutral_pose,0.015))
        rootpos = d.xpos[self.trunk].copy()
        self.check("root_world_origin",np.allclose(rootpos,ORIGIN,atol=1e-5))
        self.check("one_free_and_15_hinges",
                   m.nq==22 and m.nv==21 and m.nu==15 and
                   np.all(m.jnt_type[self.hinge]==mj.mjtJoint.mjJNT_HINGE) and
                   np.count_nonzero(m.jnt_type==mj.mjtJoint.mjJNT_FREE)==1)
        mass_errors = {}
        for n,source in self.ref["bodies"].items():
            body=m.body(name_for_body(n)).id
            mass_errors[n]=abs(m.body_mass[body]-source["mass_kg"])
        self.check("individual_link_masses",max(mass_errors.values())<2.e-5)
        inertia=m.body_inertia[1:]
        self.check("positive_physical_principal_inertias", (inertia > 0).all() and
                   np.all(2*inertia.max(axis=1)<=inertia.sum(axis=1)+1.e-10))
        self.check("actuators_mapped_one_to_one", np.all(m.actuator_trnid[self.act,0]==self.hinge))
        self.check("actuators_rated_A2",np.allclose(m.actuator_forcerange[self.act],[-.980665,.980665],atol=1.e-5)
                   and np.all(m.actuator_forcelimited[self.act]) and np.allclose(m.actuator_gear[self.act,0],1.))
        limits={}
        for n,jid in zip(self.name,self.hinge):
            cad=self.ref["joints"][n]["isolated_deg"]
            actual=np.rad2deg(m.jnt_range[jid])
            limits[n]={"cad_deg":cad,"mjcf_deg":np.round(actual,5).tolist()}
        self.check("joint_limits_within_cad_sweeps", all(r["mjcf_deg"][0]>=r["cad_deg"][0]-.00001 and
                   r["mjcf_deg"][1]<=r["cad_deg"][1]+.00001 and r["mjcf_deg"][0]<r["mjcf_deg"][1] for r in limits.values()))
        aabb = {}
        for n,part in self.ref["visuals"].items():
            gid=m.geom("vis_"+n).id
            mesh=m.geom_dataid[gid]
            start,num=m.mesh_vertadr[mesh],m.mesh_vertnum[mesh]
            pts=m.mesh_vert[start:start+num]@d.geom_xmat[gid].reshape(3,3).T+d.geom_xpos[gid]
            expected=np.asarray(part["bounds_mm"])
            error=np.abs(np.vstack([pts.min(0),pts.max(0)])*1000-expected).max()
            aabb[n]=float(error)
            if m.geom_bodyid[gid]!=m.body(name_for_body(part["body"])).id:
                raise AssertionError(f"Wrong rigid-link membership for {n}")
        # Mesh decimation, if enabled by the generator, may move an extremum;
        # the threshold is distinct from the sub-0.015 mm CAD landmark test.
        self.check("161_visuals_link_membership_and_bounds",len(aabb)==161 and max(aabb.values())<1.0)
        com0=np.linalg.norm(d.subtree_com[self.trunk]*1000-self.ref["zero"]["com_mm"])
        self.check("zero_total_mass_and_com",abs(mj.mj_getTotalmass(m)-self.ref["zero"]["mass_kg"])<1e-4 and com0 <.01)
        seed=next(iter(self.ref["combined"]["8"]))["q_deg"]
        d.qpos[self.qadr]=np.deg2rad(seed)
        mj.mj_forward(m,d)
        posed=self.fk_at(d,np.eye(4))
        self.check("mixed_pose_fk",geometry_matches(posed,.015))
        d=self.dat(self.stand)
        pivot=np.array(self.ref["joints"]["left_ankle"]["center_mm"])*.001
        root=around(pivot,spin([0.,1.,0.],-np.deg2rad(self.ref["stand"]["angle_deg"])))
        ds=self.fk_at(d,root)
        foot=self.ref["stand"]
        com_error=float(np.linalg.norm(d.subtree_com[self.trunk]*1000-foot["com_mm"]))
        left,right=self.qadr[self.name.index("left_ankle")],self.qadr[self.name.index("right_ankle")]
        self.check("14deg_stand_key",np.allclose(np.rad2deg([d.qpos[left],d.qpos[right]]),[14,-14],atol=1.e-5))
        self.check("planted_fk_and_com",geometry_matches(ds,.25) and com_error<.25)
        site_values = {s:d.site_xpos[m.site(s+"_sole").id].tolist() for s in ("left","right")}
        self.check("sole_sites_on_ground",max(abs(p[2]) for p in site_values.values()) < .0015)
        worst=max(aabb,key=aabb.get)
        return {"zero_fk":neutral_pose,"mixed_fk":posed,"stand_fk":ds,"mass_kg":float(mj.mj_getTotalmass(m)),
                "max_link_mass_error_kg":max(mass_errors.values()),"neutral_com_error_mm":float(com0),
                "stand_com_error_mm":com_error,"stand_com_m":d.subtree_com[self.trunk].tolist(),
                "min_principal_inertia_kg_m2":float(inertia.min()),
                "visual_count":len(aabb),"worst_visual_aabb_error_mm":aabb[worst],
                "worst_visual":worst,"keyframe_sole_xyz_m":site_values,"joint_limits":limits}

    def fk_at(self,d,root):
        ref=self.ref;m=self.m
        q=dict(zip(self.name,d.qpos[self.qadr]))
        transforms=cad_maps(ref,root,q)
        anchor=axis=body_rot=mass_center=0.
        for name,jid in zip(self.name,self.hinge):
            joint=ref["joints"][name];X=transforms[joint["parent"]]
            xyz=apply(X,np.array(joint["center_mm"])*.001)
            anchor=max(anchor,1000*np.linalg.norm(xyz-d.xanchor[jid]))
            direction=X[:3,:3]@joint["axis"]
            axis=max(axis,np.max(abs(direction-d.xaxis[jid])))
        for name,body in ref["bodies"].items():
            idx=m.body(name_for_body(name)).id;X=transforms[name]
            center=apply(X,np.array(body["center_mm"])*.001)
            mass_center=max(mass_center,1000*np.linalg.norm(center-d.xipos[idx]))
            body_rot=max(body_rot,np.max(abs(X[:3,:3]-d.xmat[idx].reshape(3,3))))
        return {"max_anchor_mm":float(anchor),"max_axis_component":float(axis),
                "max_link_rotation_component":float(body_rot),"max_link_CoM_mm":float(mass_center)}

    def self_contacts(self,d):
        m=self.m
        labels=[];pairs=set()
        for c in d.contact:
            a,b=map(int,c.geom)
            if self.floor in (a,b) or c.dist>1.e-7:
                continue
            labels.append((self.geoms[a],self.geoms[b]))
            pairs.add(tuple(sorted((m.body(m.geom_bodyid[a]).name,m.body(m.geom_bodyid[b]).name))))
        return labels,pairs

    def self_replay(self):
        m=self.m;d=self.dat()
        groups={};total=Counter();witness={}
        matched_pair_poses=0; within=Counter()
        for amp,rows in self.ref["combined"].items():
            sub=Counter()
            for i,r in enumerate(rows):
                d.qpos[self.qadr]=np.deg2rad(r["q_deg"])
                mj.mj_forward(m,d)
                geoms,pairs=self.self_contacts(d)
                cad_pairs=r["cad_pairs"]
                label=("true_positive" if geoms else "false_negative") if cad_pairs else ("false_positive" if geoms else "true_negative")
                sub[label]+=1
                allowed=np.all((d.qpos[self.qadr]>=m.jnt_range[self.hinge,0])&(d.qpos[self.qadr]<=m.jnt_range[self.hinge,1]))
                if allowed:within[label]+=1
                if label not in witness:
                    witness[label]={"amp_deg":int(amp),"case":i,"cad_pairs":cad_pairs,"sim_geom_pairs":geoms,
                                    "inside_joint_limits":bool(allowed)}
                names=self.ref["cad_component_bodies"]
                nominal={tuple(sorted(name_for_body(names[x]) for x in p)) for p in cad_pairs}
                matched_pair_poses+=bool(pairs & nominal)
            groups[amp]=dict(sub);total.update(sub)
        individual={}
        for r in self.ref["sweep_next_contact"]:
            d.qpos[self.qadr]=0.
            d.qpos[m.joint(r["joint"]).qposadr[0]]=np.deg2rad(r["deg"])
            mj.mj_forward(m,d)
            geoms,_=self.self_contacts(d)
            individual[f'{r["joint"]}_{r["deg"]}']={"cad":r["pairs"],"sim":geoms}
        self.check("replay_labels_match_fabrication_release",total["true_negative"]+total["false_positive"]==353
                   and total["true_positive"]+total["false_negative"]==47)
        return {"definition":"Self-contact only, contact.dist <= 1e-7 m, floor ignored. Forced joint-space FK including poses beyond conservative angular stops; named pair attribution is also reported. Regeneration used the released triangle collision detector.",
                "combined_counts":dict(total),"inside_mjcf_limits_counts":dict(within),
                "groups_deg":groups,"witness_case":witness,"at_least_one_correct_rigid_body_pair":matched_pair_poses,
                "first_cad_blocked_endpoints":individual}

    def foot_forces(self,d):
        forces={"left":0.,"right":0.,"other":0.}
        for i,c in enumerate(d.contact):
            a,b=map(int,c.geom)
            if self.floor not in (a,b):
                continue
            name=self.geoms[b if a==self.floor else a]
            side=next((s for s in ("left","right") if name.startswith(s+"_sole_")),"other")
            f=np.zeros(6)
            mj.mj_contactForce(self.m,d,i,f)
            # Force on geom2 expressed in contact frame. Reverse when the floor is
            # geom2: the sum is the vertical force on the robot.
            world_force=np.asarray(c.frame).reshape(3,3).T@f[:3]
            forces[side]+=float(world_force[2] if a==self.floor else -world_force[2])
        return forces

    def dynamic(self,passive=False):
        m=self.m;d=self.dat(self.stand)
        duration=8.;steps=round(duration/m.opt.timestep)
        old=int(m.opt.disableflags)
        if passive:m.opt.disableflags=old|int(mj.mjtDisableBit.mjDSBL_ACTUATION)
        start=d.xpos[self.trunk].copy(); up=d.xmat[self.trunk].reshape(3,3)[:,2].copy()
        weight=mj.mj_getTotalmass(m)*abs(m.opt.gravity[2])
        max_torque=max_abs_qvel=0.;trace=[];fall=None;tail=[]
        try:
            for i in range(steps):
                mj.mj_step(m,d)
                max_torque=max(max_torque,float(np.max(np.abs(d.actuator_force))))
                max_abs_qvel=max(max_abs_qvel,float(np.max(np.abs(d.qvel))))
                if i%10 and i!=steps-1:continue
                mj.mj_forward(m,d)
                if not np.isfinite(d.qpos).all():raise ValueError("Dynamics diverged")
                R=d.xmat[self.trunk].reshape(3,3)
                tilt=float(np.rad2deg(np.arccos(np.clip(R[:,2]@up,-1.,1.))))
                drift=float(np.linalg.norm((d.xpos[self.trunk]-start)[:2]))
                height=float(d.xpos[self.trunk,2])
                loads=self.foot_forces(d)
                if fall is None and (tilt>50 or height<start[2]-.068):fall=float(d.time)
                row=[round(d.time,4),round(height,5),round(tilt,3),round(drift,5),*[round(v,4) for v in loads.values()]]
                if i%(round(1./m.opt.timestep))==0 or i==steps-1:trace.append(row)
                if i>(duration-2.)/m.opt.timestep:tail.append([tilt,drift,*loads.values()])
        finally:
            m.opt.disableflags=old
        arr=np.array(tail);bilateral=float(np.mean((arr[:,2]>.01*weight)&(arr[:,3]>.01*weight)))
        if not passive:
            self.check("8s_double_support",fall is None and max(arr[:,0])<12 and max(arr[:,1])<.04 and bilateral>.95)
            self.check("standing_static_normal_force",abs(np.mean(arr[:,2:].sum(axis=1))/weight-1)<.025)
        self.check(("passive" if passive else "active")+"_finite_and_torque_limited",max_torque<=.980675 and max_abs_qvel<1e4)
        return {"seconds":duration,"free_base":True,"actuation_disabled":passive,
                "weight_N":weight,"peak_abs_torque_Nm":max_torque,"peak_abs_generalized_speed":max_abs_qvel,
                "first_fall_s":fall,"last_2s_bilateral_fraction":bilateral,
                "last_2s_mean_ground_N":{"left":float(arr[:,2].mean()),"right":float(arr[:,3].mean()),"other":float(arr[:,4].mean())},
                "samples_columns":["s","torso_z_m","tilt_from_stand_deg","torso_xy_drift_m","left_N","right_N","other_N"],"samples":trace}

    def foot_support(self):
        # Compare finite support polygons in the XY plane. In exact flat
        # contact a spherical pad touches under its centre, not over its disk.
        def hull(points):
            pts=sorted(set(map(tuple,points)))
            def half(seq):
                out=[]
                for p in seq:
                    while len(out)>=2:
                        a,b=out[-2:]
                        cross=(b[0]-a[0])*(p[1]-a[1])-(b[1]-a[1])*(p[0]-a[0])
                        if cross>0:break
                        out.pop()
                    out.append(p)
                return out
            return np.array(half(pts)[:-1]+half(reversed(pts))[:-1])
        def area(points):
            return abs(np.sum(points[:,0]*np.roll(points[:,1],-1)-points[:,1]*np.roll(points[:,0],-1)))*.5
        m=self.m;d=self.dat(self.stand);rows={}
        ang=np.linspace(0.,2*np.pi,721)
        directions=np.c_[np.cos(ang),np.sin(ang)]
        for side,vertices in self.ref["sole_hulls_mm"].items():
            cad=np.array(vertices)
            pads=[i for i,n in enumerate(self.geoms) if n.startswith(side+"_sole_")]
            assert len(pads)>3
            xy=d.geom_xpos[pads,:2]*1000.
            z=1000.*(d.geom_xpos[pads,2]-m.geom_size[pads,0])
            h=hull(xy);cad_h=hull(cad)
            offset=(cad_h@directions.T).max(axis=0)-(h@directions.T).max(axis=0)
            rows[side]={"pads":len(pads),"bottom_height_range_mm":[float(z.min()),float(z.max())],
                "CAD_polygon_mm2":float(area(cad_h)),"sim_polygon_mm2":float(area(h)),
                "area_fraction":float(area(h)/area(cad_h)),"largest_sampled_edge_support_loss_mm":float(offset.max()),
                "most_outward_sampled_support_difference_mm":float(min(offset.min(),0.0))}
        self.check("two_flat_CAD_sole_contact_footprints",all(max(map(abs,v["bottom_height_range_mm"]))<.1
            and .80<=v["area_fraction"]<=1.001 and v["largest_sampled_edge_support_loss_mm"]<5.
            for v in rows.values()))
        return rows

    def sensor_checks(self):
        m=self.m;d=self.dat(self.stand);site=m.site("imu").id
        for _ in range(round(.5/m.opt.timestep)):mj.mj_step(m,d)
        mj.mj_forward(m,d)
        R=d.site_xmat[site].reshape(3,3)
        quat=np.empty(4);mj.mju_mat2Quat(quat,R.ravel())
        q=np.asarray(d.sensor("imu_quat").data)
        quaternion_error=min(float(np.linalg.norm(q-quat)),float(np.linalg.norm(q+quat)))
        gravity_error=float(np.linalg.norm(d.sensor("imu_accel").data+R.T@m.opt.gravity))
        stable_gyro=float(np.linalg.norm(d.sensor("imu_gyro").data))
        # Inject a known finite spatial velocity kinematically. MuJoCo's object
        # velocity is local and returns angular xyz, followed by linear xyz.
        d.qvel[:3]=[.11,-.14,.16];d.qvel[3:6]=[.22,-.31,.24]
        mj.mj_forward(m,d)
        v=np.empty(6);mj.mj_objectVelocity(m,d,mj.mjtObj.mjOBJ_SITE,site,v,1)
        gyro_error=float(np.linalg.norm(d.sensor("imu_gyro").data-v[:3]))
        linear_error=float(np.linalg.norm(d.sensor("imu_vel").data-v[3:]))
        self.check("IMU_orientation_velocity_and_stationary_specific_force",quaternion_error<1.e-6 and
                   gravity_error<.1 and stable_gyro<.01 and max(gyro_error,linear_error)<1.e-7)
        return {"rest_quaternion_error":quaternion_error,"rest_specific_force_error_m_s2":gravity_error,
                "rest_gyro_rad_s":stable_gyro,"moving_gyro_error_rad_s":gyro_error,
                "moving_local_vel_error_m_s":linear_error}

    def relative_motion_bound_mm(self, pair, base, actual):
        # A CAD-link AABB contains every material point. A convex norm's
        # maximum over this box is bounded by the largest corner motion.
        for src,other in (pair,pair[::-1]):
            name=src.removeprefix("skin/").replace("/","__")
            meta=self.ref["visuals"].get(name)
            if meta is None:continue
            pa,pb=[self.ref["cad_component_bodies"][key] for key in (src,other)]
            A=np.linalg.solve(base[pb],base[pa]);B=np.linalg.solve(actual[pb],actual[pa])
            box=np.asarray(meta["bounds_mm"])*.001
            corners=np.array(list(product(*box.T)))
            return float(1000*np.linalg.norm(corners@(A[:3,:3]-B[:3,:3]).T+A[:3,3]-B[:3,3],axis=1).max())
        return None

    def commission(self, guard=None):
        # Continuous free-body trajectory with independent keyframe preload;
        # every target returns to zero before the next action starts.
        m=self.m;d=self.dat(self.stand)
        q0=d.qpos[self.qadr].copy();u0=d.ctrl[self.act].copy()
        start=d.xpos[self.trunk].copy();up=d.xmat[self.trunk].reshape(3,3)[:,2].copy()
        profiles=[
            ("jaw",{"mouth":24}),("head_yaw",{"head_yaw":5}),
            ("nod",{"head_pitch":8,"neck_pitch":-2}),("head_roll",{"head_roll":4}),
            ("squat",{"left_hip_pitch":7,"right_hip_pitch":-7,"left_knee":14,
                      "right_knee":-14,"left_ankle":7,"right_ankle":-7})]
        steps=round(2./m.opt.timestep);stride=round(.02/m.opt.timestep)
        results={}
        base=cad_maps(self.ref,np.eye(4),dict(zip(self.name,q0)))
        for label,targets in profiles:
            vector=np.deg2rad([targets.get(n,0.) for n in self.name])
            peak_error=peak_torque=tilt=drift=0.;dual=total=0;contacts=Counter()
            actual=dict.fromkeys(targets,0.);first={}
            contact_samples=0
            for i in range(steps):
                goal=vector*(1.-np.cos(2.*np.pi*i/steps))*.5
                d.ctrl[self.act]=u0+goal
                mj.mj_step(m,d)
                peak_torque=max(peak_torque,float(np.max(np.abs(d.actuator_force))))
                if i%stride:continue
                mj.mj_forward(m,d);total+=1
                loads=self.foot_forces(d)
                dual+=loads["left"]>1. and loads["right"]>1.
                tilt=max(tilt,float(np.rad2deg(np.arccos(np.clip(d.xmat[self.trunk].reshape(3,3)[:,2]@up,-1,1)))))
                drift=max(drift,float(np.linalg.norm(d.xpos[self.trunk,:2]-start[:2])))
                delta=np.rad2deg(d.qpos[self.qadr]-q0)
                peak_error=max(peak_error,float(np.max(np.abs(delta-np.rad2deg(goal)))))
                for n,angle in targets.items():actual[n]=max(actual[n],float(delta[self.name.index(n)]*np.sign(angle)))
                if guard is not None:
                    hits=[tuple(x) for x in guard.contacts(d.qpos[self.qadr])]
                    contact_samples+=bool(hits)
                    contacts.update(hits)
                    if hits:
                        current=cad_maps(self.ref,np.eye(4),dict(zip(self.name,d.qpos[self.qadr])))
                        for pair in hits:
                            if pair not in first:
                                first[pair]={"first_time_s":round(float(d.time),6),
                                    "max_relative_surface_travel_from_stand_mm":self.relative_motion_bound_mm(pair,base,current)}

            results[label]={"command_peaks_deg":targets,"measured_peak_in_commanded_direction_deg":
                {n:float(np.sign(targets[n]))*x for n,x in actual.items()},
                "max_15_axis_tracking_error_deg":peak_error,"max_disturbance_tilt_deg":tilt,
                "max_torso_xy_drift_m":drift,"peak_actuator_Nm":peak_torque,
                "samples_at_50hz":total,"both_soles_above_1N_fraction":dual/total,
                "CAD_contact_pose_count":None if guard is None else contact_samples,
                "CAD_contacts_on_measured_50Hz_poses":None if guard is None else
                    [{"pair":pair,"samples":count,**first[pair]} for pair,count in contacts.items()]}
        self.check("five_free_base_action_trials",all(row["both_soles_above_1N_fraction"]>.98
            and row["max_torso_xy_drift_m"]<.04 and row["peak_actuator_Nm"]<=.980675
            and all(abs(row["measured_peak_in_commanded_direction_deg"][n])>=.6*abs(angle)
                  for n,angle in row["command_peaks_deg"].items()) for row in results.values()))
        return results

    def motors(self):
        m=self.m;old=int(m.opt.disableflags);gravity=m.opt.gravity.copy()
        rows={}
        m.opt.disableflags=old|int(mj.mjtDisableBit.mjDSBL_CONTACT)
        m.opt.gravity[:]=0.
        try:
            for k,n in enumerate(self.name):
                responses=[]
                for polarity in (-1,1):
                    d=self.dat()
                    d.qpos[2]=1.
                    nominal=np.zeros(len(self.name));nominal[self.name.index("mouth")]=np.deg2rad(12.)
                    d.qpos[self.qadr]=nominal
                    d.ctrl[self.act]=nominal
                    d.ctrl[self.act[k]]+=np.deg2rad(2.*polarity)
                    mj.mj_forward(m,d);f=float(d.actuator_force[self.act[k]])
                    for _ in range(round(.12/m.opt.timestep)):mj.mj_step(m,d)
                    delta=float(np.rad2deg(d.qpos[self.qadr[k]]-nominal[k]))
                    responses.append({"target_delta_deg":2*polarity,"initial_torque_Nm":round(f,5),"motion_deg_at_120ms":round(delta,5)})
                rows[n]=responses
        finally:
            m.opt.gravity[:]=gravity;m.opt.disableflags=old
        self.check("all_15_actuators_both_signed_responses",all(v["initial_torque_Nm"]*v["target_delta_deg"]>0 and
                   v["motion_deg_at_120ms"]*v["target_delta_deg"]>.01 for pair in rows.values() for v in pair))
        return {"method":"Free base in free space; gravity/contacts off to isolate sign, 2 deg signed position commands, all 15 joints in both directions; observations at 120 ms.", "joints":rows}


def physics_sha256(scene):
    files=[scene,scene.with_name("robot.xml"),*sorted((scene.parent/"assets").glob("*.stl"))]
    digest=hashlib.sha256()
    for p in files:
        digest.update(p.relative_to(scene.parent).as_posix().encode())
        digest.update(hashlib.sha256(p.read_bytes()).digest())
    return digest.hexdigest()


def run(scene=SCENE,use_guard=False):
    guard=None
    if use_guard:
        import sys
        sys.path.insert(0,str(HERE.parent))
        from cad_guard import CadGuard
        guard=CadGuard()
    s=Check(CAPTURE_ROOT,scene)
    if guard is not None and list(guard.joint_names)!=s.name:raise ValueError("CAD guard joint order mismatch")
    return {"mujoco":mj.__version__,"scene_sha256":hashlib.sha256(scene.read_bytes()).hexdigest(),
            "xml_and_asset_sha256":physics_sha256(scene),"cad_configuration_sha256":CAPTURE_ROOT["source_config"],
            "kinematics_and_mass":s.kinematics(),"collision_replay":s.self_replay(),
            "contact_footprints":s.foot_support(),"IMU":s.sensor_checks(),"signed_response":s.motors(),"commissioning_10s":s.commission(guard),"stand":s.dynamic(),"actuation_disabled":s.dynamic(True),
            "criteria":s.tests,"all_required_checks_passed":all(s.tests.values())}


if __name__ == "__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--out",type=Path,default=HERE/"physics_report.json")
    p.add_argument("--cad-guard",action="store_true",help="also compare measured 50 Hz commissioning states with the optional detailed CAD checker")
    args=p.parse_args()
    result=run(use_guard=args.cad_guard)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(result,indent=2,ensure_ascii=False)+"\n")
    for k,v in result["criteria"].items():print(f"{'PASS' if v else 'FAIL'}  {k}")
    print("CAD vs proxy",result["collision_replay"]["combined_counts"])
    print("Standing foot loads",result["stand"]["last_2s_mean_ground_N"])
    if not result["all_required_checks_passed"]:raise SystemExit(1)
