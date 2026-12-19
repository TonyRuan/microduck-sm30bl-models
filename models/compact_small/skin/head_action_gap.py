"""Registered local witness points for the two moving head links in the final actions."""
import json
from pathlib import Path
import numpy as np
import fcl
from verify import motion_maps

C=Path(__file__).resolve().parents[1]


def solid(mesh):
    bv=fcl.BVHModel()
    bv.beginModel(len(mesh.vertices),len(mesh.faces))
    bv.addSubModel(np.ascontiguousarray(mesh.vertices),np.ascontiguousarray(mesh.faces))
    bv.endModel()
    return fcl.CollisionObject(bv)


def standing_gaps(layout, meshes):
    d=json.loads((C/'outputs/validation/actions.json').read_text())
    j=layout['joints']
    carrier=solid(meshes['head_carrier'])
    roll=solid(meshes['head_yaw_roll'])
    angles={n:sorted({q['q_deg'].get('head_roll',0.) for q in seq['records']}) for n,seq in d['actions'].items()}
    domain=sorted(set(a for group in angles.values() for a in group))
    required=np.linspace(domain[0],domain[-1],int(np.ceil((domain[-1]-domain[0])/.05))+1)
    data={}
    for deg in sorted(set(np.round(required,5))|set(domain)):
        h=motion_maps(j,{'head_roll':deg})
        local=np.linalg.inv(h['head_roll'])@h['head_yaw']
        roll.setTransform(fcl.Transform(local[:3,:3],local[:3,3]))
        r=fcl.DistanceResult()
        fcl.distance(carrier,roll,fcl.DistanceRequest(enable_nearest_points=True),r)
        p0,p1=r.nearest_points
        data[deg]=dict(deg=float(deg),gap_mm=round(r.min_distance,6),
            xyz_on_carrier_in_neutral_file=np.round(p0,3).tolist(),
            xyz_on_yawroll_in_neutral_file=np.round((np.linalg.inv(local)@np.r_[p1,1])[:3],3).tolist())
    worst=min(data.values(),key=lambda r:r['gap_mm'])
    axis=np.array(j['head_roll']['axis']);c=np.array(j['head_roll']['center'])
    radius=float(np.linalg.norm(np.cross(meshes['head_yaw_roll'].vertices-c,axis),axis=1).max())
    angle_step=float(np.max(np.diff(required)))
    # Any point of the moving link is displaced by at most this distance
    # between an arbitrary posture and the nearest angular sample.
    between=2*radius*np.sin(np.deg2rad(angle_step)/4)
    scoped={key:min((data[z] for z in angles[key]),key=lambda r:r['gap_mm']) for key in angles}
    return dict(actions_configuration_sha256=d['configuration_sha256'],standing_ankle_deg=d['standing_ankle_deg'],
        axis='Actual mesh-to-mesh distance. The carrier is held in its local frame, and upstream whole-head and planted-ankle transformations cancel. The moving link rotates about the actual head-roll shaft.',
        sampled_nearest_per_action=scoped,roll_range_deg=[domain[0],domain[-1]],step_deg=round(angle_step,6),
        interval_samples=len(data),minimum_sample=worst,
        continuous_unloaded_lower_bound_mm=round(worst['gap_mm']-between,4),
        max_moving_radius_mm=round(radius,3),
        note_zh='五个双脚支撑动作内，头部仅横滚 ±4°。横滚盒和嘴部盒通过头壳及末端头架形成并联支撑；两条路径的分载、舵机与轴承游隙尚未实测。单件端口刚度不能给出最近点的受载相对位移。装齐上壳、螺钉、嘴部和额定配重后，双脚平放，踝角 14°，依次执行五个动作并在姿态保持时测量。用标定内窥镜从侧面测量支架间距，或在停驻时用薄塞尺从侧面测量；跟踪各动作给出的两个局部坐标附近和邻接边。比较抬托头部去载与自然承重的间隙，正反向接近以计入回差；运行中的摩擦痕和间隙另行观察。')
