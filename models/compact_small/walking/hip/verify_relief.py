"""Independently check the complete angular travel and the original 400 labelled poses."""
from pathlib import Path
import json
import sys

import fcl
import numpy as np

HERE=Path(__file__).resolve().parent
SIM=HERE.parents[1]/'simulation'
sys.path.insert(0,str(SIM))
from cad_guard import CadGuard
from patch import HipCadGuard


def verify_angular_gap(original, revised):
    params=json.loads((SIM/'model/parameters.json').read_text())
    meta=json.loads((SIM/'cad_guard/geometry.json').read_text())
    result={}
    with np.load(SIM/'cad_guard/triangles.npz') as arrays:
        for side in ('left','right'):
            key=side+'_hip_yaw'
            saddle=side+'_hip_roll/F01_fixed_saddle'
            idx=original.names.index(saddle)
            joint=meta['joints'][key]
            assert joint['axis']==[0.,0.,-1.]
            assert meta['components'][idx]['motion']==key
            axis=np.array(joint['center'])
            rs=np.linalg.norm(arrays[f'v{idx}'][:,:2]-axis[:2],axis=1)
            radius=float(rs.max())
            low,high=params['joints'][key]['joint_range_deg']
            # Add near-neutral witnesses where the legacy tangent switched sign.
            ds=np.unique(np.r_[np.linspace(low,high,int((high-low)*10)+1),
                               -.0001,-.00001,0.,.00001,.0001])
            rows={}
            for name,guard in [('before',original),('after',revised)]:
                trunk=guard.objects[guard.names.index('trunk')]
                other=guard.objects[idx]
                trunk.setTransform(fcl.Transform())
                cd=fcl.CollisionRequest(num_max_contacts=1,enable_contact=True)
                dd=fcl.DistanceRequest()
                contact=[]
                closest=1.e6
                far=0.
                for d in ds:
                    a=-np.deg2rad(d)
                    R=np.array([[np.cos(a),-np.sin(a),0],[np.sin(a),np.cos(a),0],[0,0,1.]])
                    other.setTransform(fcl.Transform(R,axis-R@axis))
                    hit=fcl.CollisionResult()
                    if fcl.collide(trunk,other,cd,hit):
                        contact.append({'yaw_deg':float(d),'surface_mm':list(hit.contacts[0].pos)})
                        gap=0.
                    else:
                        gap=fcl.distance(trunk,other,dd,fcl.DistanceResult())
                    closest=min(closest,gap)
                    far=max(far,gap)
                rows[name]=dict(samples=len(ds),contacts=contact,min_distance_mm=closest,max_distance_mm=far)
            # The distance function is 1-Lipschitz under a rigid displacement.
            # Any point on a saddle moves at most this far within a half cell.
            allowance=2.*radius*np.sin(np.deg2rad(.05)/2.)
            guarantee=max(0.,rows['after']['min_distance_mm']-allowance)
            assert guarantee>.65,(side,guarantee)
            result[side]=dict(joint=key,range_deg=[low,high],sample_interval_deg=.1,
                              max_hinge_radius_mm=radius,interpolation_motion_bound_mm=allowance,
                              continuous_nominal_clearance_lower_bound_mm=guarantee,**rows)
    return result


def verify_cases(guard):
    capture=json.loads((SIM/'checks/cad_reference.json').read_text())
    assert list(guard.joint_names)==capture['joint_order']
    after_clear=before_clear=new_pairs=lost_unrelated=0
    removed={}
    for group,poses in capture['combined'].items():
        for pose in poses:
            before={tuple(sorted(x)) for x in pose['cad_pairs']}
            after={tuple(sorted(x)) for x in guard.contacts(np.deg2rad(pose['q_deg']))}
            before_clear+=not before
            after_clear+=not after
            new_pairs+=len(after-before)
            for pair in before-after:
                if 'trunk' not in pair:
                    lost_unrelated+=1
                key=' | '.join(pair)
                removed[key]=removed.get(key,0)+1
    assert new_pairs==0 and lost_unrelated==0
    return dict(samples=400,before_clear=before_clear,after_clear=after_clear,
                new_pairs=new_pairs,lost_unrelated=lost_unrelated,removed_pair_pose_counts=removed)


def main():
    original=CadGuard()
    revised=HipCadGuard()
    angular=verify_angular_gap(original,revised)
    replay=verify_cases(revised)
    result=dict(hip_yaw_sweep=angular, release_400_poses=replay,
                scope='All dimensions nominal CAD. Continuous bound is for each hip saddle against the fixed trunk only. Other part pairs use discrete complete-body checks.')
    (HERE/'validation.json').write_text(json.dumps(result,indent=2)+'\n')
    for key,val in angular.items():
        print(key,val['before']['min_distance_mm'],val['after']['min_distance_mm'],
              val['continuous_nominal_clearance_lower_bound_mm'],flush=True)
    print(replay,flush=True)


if __name__=='__main__':
    main()
