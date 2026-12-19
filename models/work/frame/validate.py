"""Rigid articulated collision sampling in mm. Usage: validate.py [--quick]."""
import argparse
import itertools
import json
from pathlib import Path

import fcl
import manifold3d as mf
import numpy as np
import trimesh
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / 'outputs'
FRAME = OUT/'frame'
SKIN_MOTION = {'torso':None, 'head':'head_roll', 'beak':'mouth', 'left_foot':'left_ankle','right_foot':'right_ankle'}
ID = np.eye(4)


def matrix(rotation, offset):
    T = np.eye(4)
    T[:3,:3], T[:3,3] = rotation,offset
    return T


def motion_maps(joints, pose):
    after = {None:ID}
    for key,j in joints.items():
        R = Rotation.from_rotvec(np.deg2rad(pose.get(key,0))*np.array(j['axis'])).as_matrix()
        c = np.array(j['center'])
        after[key] = after[j['parent']] @ matrix(R,c-R@c)
    return after


def parts(joints, links):
    all_parts = []
    def add(name,motion,mesh,neutral=ID,module=None):
        raw = mesh.copy()
        raw.apply_transform(neutral)
        if not raw.is_watertight:
            raise ValueError(f'open mesh {name}')
        # Ignore only nominal face contacts (mount interfaces). Max shrink <0.0002 mm.
        v = raw.vertices.mean(0)+(raw.vertices-raw.vertices.mean(0))*.999999
        model = fcl.BVHModel()
        model.beginModel(len(v),len(raw.faces))
        model.addSubModel(np.ascontiguousarray(v),np.ascontiguousarray(raw.faces))
        model.endModel()
        all_parts.append(dict(name=name,motion=motion,module=module,obj=fcl.CollisionObject(model),
                              corners=trimesh.bounds.corners(raw.bounds),raw=raw))
    d = json.loads((OUT/'joint/joint_parts.json').read_text())
    meshes = {k:trimesh.load_mesh(OUT/'joint'/f'{k}.stl') for k in d['parts']}
    for k,group in [('fixed_hardware','fixed'),('moving_hardware','moving'),('rear_plug_allowance','fixed')]:
        d['parts'][k]={'group':group}
        meshes[k]=trimesh.load_mesh(OUT/'joint/clearance'/f'{k}.stl')
    for key,j in joints.items():
        for name,info in d['parts'].items():
            motion = key if info['group']=='moving' else j['parent']
            add(key+'/'+name,motion,meshes[name],np.array(j['matrix']),key)
    for name,info in links.items():
        add(name,info['motion'],trimesh.load_mesh(FRAME/info['mesh']))
    for name,motion in SKIN_MOTION.items():
        add(name,motion,trimesh.load_mesh(OUT/'skin'/f'{name}.stl'))
    return all_parts


class Checker:
    def __init__(self,joints,items):
        self.joints,self.items=joints,items
        self.indices=np.array([(i,k) for i,k in itertools.combinations(range(len(items)),2)
                        if not(items[i]['module'] and items[i]['module']==items[k]['module'])])
        self.req=fcl.CollisionRequest(num_max_contacts=1,enable_contact=False)
        self.counter=0
        self.corners=np.array([i['corners'] for i in items])
        self.narrow=0
        self.rigid_verdict={}

    def collisions(self,pose):
        maps=motion_maps(self.joints,pose)
        mats=np.array([maps[i['motion']] for i in self.items])
        w=np.einsum('pij,pkj->pki',mats[:,:3,:3],self.corners)+mats[:,:3,3][:,None,:]
        lo,hi=w.min(1),w.max(1)
        aa,bb=self.indices.T
        # Excluding micrometre-thin AABB overlap eliminates mere mating-face contact.
        hit=((np.minimum(hi[aa],hi[bb])-np.maximum(lo[aa],lo[bb])) > .0002).all(1)
        for i,T in zip(self.items,mats):
            i['obj'].setTransform(fcl.Transform(T[:3,:3], T[:3,3]))
        pairs=[]
        for a,b in self.indices[hit]:
            self.narrow+=1
            if not fcl.collide(self.items[a]['obj'],self.items[b]['obj'],self.req,fcl.CollisionResult()):
                continue
            if self.items[a]['motion']==self.items[b]['motion']:
                # Exact same relative pose for all samples: check positive intersection
                # volume rather than nearby coplanar triangle contact on bolted flanges.
                if (a,b) not in self.rigid_verdict:
                    common=trimesh.boolean.intersection([self.items[a]['raw'],self.items[b]['raw']],engine='manifold')
                    self.rigid_verdict[a,b]=bool(common.volume>0.005)
                if not self.rigid_verdict[a,b]:
                    continue
            pairs.append([self.items[a]['name'],self.items[b]['name']])
        self.counter+=1
        return pairs


def neutral_solids(check):
    # A separate solid boolean test also detects a small mesh wholly enclosed
    # in another object even if their triangle surfaces never intersect.
    items=check.items
    solids=[]
    for item in items:
        m=item['raw']
        solids.append(mf.Manifold(mf.Mesh(np.asarray(m.vertices,dtype=np.float32),np.asarray(m.faces,dtype=np.uint32))))
        assert solids[-1].status()==mf.Error.NoError, item['name']
    lo,hi=check.corners.min(1),check.corners.max(1)
    count=0
    overlaps={}
    for a,b in check.indices:
        if np.min(np.minimum(hi[a],hi[b])-np.maximum(lo[a],lo[b]))<=.0002:
            continue
        count+=1
        common=(solids[a]^solids[b]).volume()
        if common>.005:
            overlaps[items[a]['name']+' versus '+items[b]['name']]=round(common,5)
    return {'tested_positive_aabb_pairs':count,'positive_overlap_threshold_mm3':.005,'overlaps_mm3':overlaps}

def main():
    args=argparse.ArgumentParser()
    args.add_argument('--quick',action='store_true')
    args.add_argument('--range',type=int,default=10)
    args=args.parse_args()
    m=json.loads((FRAME/'placement.json').read_text())
    j=m['joints']
    items=parts(j,m['links'])
    check=Checker(j,items)
    neutral=check.collisions({})
    print('neutral collisions',neutral,flush=True)
    if args.quick:
        return
    solid_check=neutral_solids(check)
    print("neutral solid booleans",solid_check,flush=True)
    unit={}
    for name in j:
        lower,upper=j[name]['original_range_deg']
        values=[a for a in range(-args.range,args.range+1) if lower<=a<=upper and a]
        unit[name]={str(a):pairs for a in values if (pairs:=check.collisions({name:a}))}
    broad={}
    isolated_limit=json.loads((OUT/'validation/joint_test.json').read_text())['single_module_sweep_with_fasteners_plug_allowance']
    for name in j:
        ends={}
        for sign,limit in zip((-1,1),j[name]['original_range_deg']):
            stop=min(abs(int(round(limit))),abs(isolated_limit[str(sign)]['clear_through_deg']))
            last=0
            obstruction=[]
            for degree in range(1,stop+1):
                obstruction=check.collisions({name:sign*degree})
                if obstruction:
                    break
                last=degree
            ends[str(sign)]={'last_clear_deg':sign*last,'first_collision_deg':sign*(last+1) if obstruction else None,
                            'first_pairs':obstruction,'max_angle_considered_deg':sign*stop}
        broad[name]=ends
    rng=np.random.default_rng(314159)
    mixed=[]
    for idx in range(128):
        q={k:float(rng.uniform(max(-args.range,j[k]['original_range_deg'][0]),min(args.range,j[k]['original_range_deg'][1]))) for k in j}
        pairs=check.collisions(q)
        if pairs:
            mixed.append(dict(index=idx,pairs=pairs,pose=q))
    # Coupled screening keeps the two long legs apart. Include stress corners
    # for the four hip yaw/roll coordinates as well as uniform 15-axis samples.
    coupled = []
    limits = {k:[max(-2 if k.endswith(('hip_roll','hip_yaw')) else -args.range,j[k]['original_range_deg'][0]),
                 min(2 if k.endswith(('hip_roll','hip_yaw')) else args.range,j[k]['original_range_deg'][1])] for k in j}
    selected = [k for k in j if k.endswith(('hip_roll','hip_yaw'))]
    corner_values=list(itertools.product((-2,2),repeat=4))
    for idx in range(512):
        q={k:float(rng.uniform(*limits[k])) for k in j}
        if idx<256:
            q.update(zip(selected,corner_values[idx % len(corner_values)]))
        if (pairs:=check.collisions(q)):
            coupled.append(dict(index=idx,pairs=pairs,pose=q))
    directional_limits={k:list(b) for k,b in limits.items()}
    directional_limits.update(left_hip_roll=[-2,args.range],right_hip_roll=[-args.range,2],
                              left_hip_yaw=[-args.range,2],right_hip_yaw=[-2,args.range])
    directional=[]
    corners=list(itertools.product(*[directional_limits[k] for k in selected]))
    for idx in range(512):
        q={k:float(rng.uniform(*directional_limits[k])) for k in j}
        if idx<256:
            q.update(zip(selected,corners[idx % len(corners)]))
        if (pairs:=check.collisions(q)):
            directional.append(dict(index=idx,pairs=pairs,pose=q))
    result=dict(algorithm='FCL triangle mesh BVH; 0.0002 mm broadphase overlap threshold and per-mesh 1 ppm shrink to suppress coplanar attachment contacts. Intra-module pairs are evaluated by module test, independently. Includes modeled module fasteners and paired rear plug allowances. External skin hardware separately checked; flexible cable routing, compliance, and floor contacts omitted. Rigid coplanar interfaces producing numerical contact require >0.005 mm³ manifold mesh overlap. Discrete samples do not certify the continuous range.',
                parts=len(items),neutral_pairs=neutral,neutral_positive_volume_test=solid_check,single_joint_contiguous=broad,coupled_limits_deg=limits,coupled_poses=512,coupled_collisions=coupled,directional_limits_deg=directional_limits,directional_poses=512,directional_collisions=directional,single_joint_symmetric_limit_deg=args.range,single_joint_step_deg=1,single_joint_collision=unit,
                combined_seed=314159, combined_count=128,combined_collisions=mixed,
                combined_scope='independent uniform samples for all 15 joints within symmetric limit clipped to official limits',
                tested_poses=check.counter,narrowphase_tests=check.narrow, pairs_per_pose=len(check.indices))
    (FRAME/'motion-check.json').write_text(json.dumps(result,indent=2)+'\n')
    print('poses',check.counter,'unit conflicts',{k:len(v) for k,v in unit.items() if v},
          'combined conflicts',len(mixed),'coupled conflicts',len(coupled),'directional conflicts',len(directional),flush=True)

if __name__=='__main__':
    main()
