"""Neutral pose outer envelopes and one-coordinate translation probes, current CAD in mm."""
from pathlib import Path
import sys,json
import numpy as np
sys.dont_write_bytecode=True
HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(HERE.parents[1]/'print/audit'))
from penetration import BooleanStation,OUT,read
from join import gather,clashes
from scipy.spatial.distance import cdist
import fcl
st=BooleanStation()
layout=read(OUT/'frame/placement.json')
joints=layout['joints']
names=st.names
modules={k for k in joints}
# Exact bounds from retained triangles. The legacy corners are broad-phase boxes.
for i,name in enumerate(names):
    mesh=st.mesh(i)
    st.low[i],st.high[i]=mesh.bounds
def part(i):
 return names[i].removeprefix('skin/').split('/')[0]
def sub(k):
 return {k}|{q for a in joints if joints[a]['parent']==k for q in sub(a)}
def shell_of(i):
 return names[i].startswith('skin/') or names[i]=='rear_tray'
def extents(ids):
 idx=np.array(ids);lo=st.low[idx].min(axis=0);hi=st.high[idx].max(axis=0)
 return dict(min=lo.round(4).tolist(),max=hi.round(4).tolist(),span=(hi-lo).round(4).tolist(),
             limits=[[names[idx[st.low[idx,k].argmin()]],names[idx[st.high[idx,k].argmax()]]] for k in range(3)])
all_ids=list(range(len(names)))
cases={'all':all_ids,'no_skin':[i for i in all_ids if not shell_of(i)],
       'all_modules':[i for i in all_ids if part(i) in modules],
       'servo_and_horns':[i for i in all_ids if 'REF_SM30BL' in names[i]],
       'head':[i for i in all_ids if part(i) in sub('head_pitch') or st.parts[i]['motion'] in sub('head_pitch')],
       'body':[i for i in all_ids if part(i) in ['body_L','body_R','trunk','rear_tray','left_hip_yaw','right_hip_yaw']],
       'leg':[i for i in all_ids if part(i).startswith('left_')],
       'ankles':[i for i in all_ids if part(i) in ['left_ankle','right_ankle']],
       'feet':[i for i in all_ids if part(i) in ['left_foot','right_foot']]}
for k in sorted(modules):cases[k]=[i for i in all_ids if part(i)==k]
bounds={k:extents(ids) for k,ids in cases.items()}
for k,data in bounds.items():
 if k not in modules:print(k,data,flush=True)
(HERE/'bounds.json').write_text(json.dumps(bounds,indent=2)+'\n')

def probe(label,moving_parts,vector,exclude,limit=40.):
    vector=np.array(vector,dtype=float);vector/=np.linalg.norm(vector)
    results={}
    for mode in ['all','modules','case_horn']:
        if mode=='all':selected=[i for i in all_ids if part(i) not in exclude]
        elif mode=='modules':selected=cases['all_modules']
        else:selected=cases['servo_and_horns']
        A=np.array([i for i in selected if part(i) in moving_parts],int)
        B=np.array([i for i in selected if part(i) not in moving_parts],int)
        if not len(A) or not len(B):continue
        baseline=set()
        def hit(d):
            delta=d*vector
            mask=np.all(np.minimum(st.high[A,None,:]+delta,st.high[B])-np.maximum(st.low[A,None,:]+delta,st.low[B])>.00005,axis=2)
            for a,b in zip(*np.where(mask)):
                i,j=A[a],B[b]
                if (i,j) in baseline:continue
                st.solids[i].setTranslation(delta)
                clash=fcl.collide(st.solids[i],st.solids[j],fcl.CollisionRequest(),fcl.CollisionResult())
                st.solids[i].setTranslation(np.zeros(3))
                if not clash:continue
                if d==0.:
                    baseline.add((i,j));continue
                return i,j
        hit(0.)
        min_d=0.;end=None
        for d in np.arange(.25,limit+.01,.25):
            pair=hit(d)
            if not pair:min_d=d;continue
            lo,hi=min_d,d
            for _ in range(10):
                m=(lo+hi)/2
                current=hit(m)
                if current:hi=m;pair=current
                else:lo=m
            i,j=pair
            t=float(hi+.5)
            common=st.body(i).translate(vector*t)^st.body(j)
            end=dict(first_contact_mm=round(float(hi),4),pair=[names[i],names[j]],sample_mm=round(t,4),overlap_mm3=round(common.volume(),5));break
        results[mode]={'first':end,'baseline_pairs':[[names[i],names[j]] for i,j in baseline]}
    v=dict(label=label,search_limit_mm=limit,moving=sorted(moving_parts),omitted=exclude,vector=vector.tolist(),results=results)
    print(label,[(k,h['first']) for k,h in results.items()],flush=True)
    return v
def center(k):return np.array(joints[k]['center'])
def shorten(label,a,b,extras,omit):
 d=center(a)-center(b);d[1]=0
 v=probe(label,sub(b)|set(extras),d,omit)
 v['center_distance_xz_mm']=float(np.linalg.norm(d))
 return v
checks=[]
head=sub('head_pitch')|{'head_carrier','head_yaw_roll','head_pitch_yaw','head_L','head_R','face','eye_ring','camera_blank','lamp_blank','lower_bill'}
checks.append(shorten('neck XZ','neck_pitch','head_pitch',head,['neck_front','neck_rear']))
checks.append(probe('neck down',head,[0,0,-1],['neck_front','neck_rear']))
checks.append(probe('head rear',head,[-1,0,0],['neck_front','neck_rear'],limit=70.))
checks.append(probe('head rear down',head,[-2,0,-1],['neck_front','neck_rear'],limit=30.))
for side in ['left','right']:
 f=lambda p:side+'_'+p
 checks.append(shorten(side+' thigh XZ',f('hip_pitch'),f('knee'),[f('shin'),f('foot')],[f('thigh')]))
 checks.append(shorten(side+' shin XZ',f('knee'),f('ankle'),[f('foot')],[f('shin')]))
 checks.append(probe(side+' feet inward',sub(f('ankle'))|{f('foot')},[0,-1 if side=='left' else 1,0],[f('shin')]))
 leg={part(i) for i in all_ids if part(i).startswith(side+'_')}
 checks.append(probe(side+' leg inward',leg,[0,-1 if side=='left' else 1,0],['body_L','body_R','trunk']))
 checks.append(probe(side+' under hip inward',sub(f('hip_pitch'))|{f('foot'),f('shin'),f('thigh')},[0,-1 if side=='left' else 1,0],[f('roll_pitch')]))
 checks.append(probe(side+' hip up',sub(f('hip_roll'))|{f('foot'),f('shin'),f('thigh'),f('roll_pitch')},[0,0,1],[f('yaw_roll')]))
# Independent sample at a user-relevant 10 mm rear / 5 mm down displacement.
A=np.array([i for i in all_ids if part(i) in head])
B=np.array([i for i in all_ids if part(i) not in head and part(i) not in ('neck_front','neck_rear')])
d=np.array([-10.,0.,-5.]);collision=clashes(st,A,B,d)
lo=np.minimum(st.low[A].min(axis=0)+d,st.low[B].min(axis=0));hi=np.maximum(st.high[A].max(axis=0)+d,st.high[B].max(axis=0))
trial=dict(offset_mm=d.tolist(),omitted=['neck_front','neck_rear'],first_contact=collision,span_xyz_mm=(hi-lo).tolist(),
           neck_axis_xz_distance_mm=float(np.linalg.norm((center('head_pitch')+d-center('neck_pitch'))[[0,2]])))
(HERE/'head_offset.json').write_text(json.dumps(trial,indent=2)+'\n')
(HERE/'probes.json').write_text(json.dumps(checks,indent=2)+'\n')
