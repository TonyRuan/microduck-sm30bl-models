"""Matched 20 s knee spring screening on the lightweight 15-axis robot."""
from pathlib import Path
import sys, os, json, csv, math, xml.etree.ElementTree as ET
for k in ('OMP_NUM_THREADS','MKL_NUM_THREADS','OPENBLAS_NUM_THREADS','VECLIB_MAXIMUM_THREADS'): os.environ[k]='1'
D=Path(__file__).resolve().parent
ROOT=D.parents[1]
sys.path.insert(0,str(ROOT/"weight_review"))
from evaluate import audit, Walker, mj, np
SRC=ROOT/'weight_review/evaluation/one_face_keep_hips.xml'
def model(k,ref=1.2):
    tree=ET.parse(SRC)
    for mesh in tree.findall("asset/mesh"):
        mesh.set('file',os.path.relpath(SRC.parent / mesh.get('file'),D))
    key=tree.find('.//key[@name="stand"]')
    ctrl=np.fromstring(key.get('ctrl'),sep=' ')
    for i,side,sign in [(3,'left',-1),(13,'right',1)]:
        j=tree.find('.//joint[@name="'+side+'_knee"]')
        j.set('stiffness',str(k))
        j.set('springref',str(sign*ref))
        ctrl[i]-=sign*k*ref/12.
    key.set('ctrl',' '.join(map(str,ctrl)))
    name=f'ks_{k:.3f}_ref_{ref:.2f}'
    tree.getroot().set('model',name)
    path=D/(name+'.xml')
    tree.write(path,encoding="utf-8",xml_declaration=True)
    return path
def trial(k,ref,policy,ratio):
    path=model(k,ref) if k else SRC
    env=Walker(path,ratio)
    m=env.model
    d=env.data
    mj.mj_resetDataKeyframe(m,d,env.key)
    mj.mj_forward(m,d)
    idx=[3,13]
    assert np.allclose(m.actuator_gainprm[idx,0],12.)
    qs=d.qfrc_spring[env.va[idx]]
    np.testing.assert_allclose(qs,[-k*ref,k*ref],atol=1.e-9)
    hold=d.actuator_force[idx].copy()
    np.testing.assert_allclose(hold+qs,[-.51426,.48091],atol=1.e-7)
    rec=audit.measure(env,policy,True,ratio)
    env.close()
    q=np.asarray(env.positions)[:,idx]*np.array([1,-1])
    rec.update(model=path.name,sha256=audit.digest(path),k_Nm_per_rad=k,ref_rad=ref,stand_knee_motor_Nm=hold.tolist(),spring_range_Nm=[float(k*(ref+v)) for v in [q.min(),q.max()]])
    tr=rec['trial_50Hz']
    ax=rec['axes_1kHz']
    others=[a for a in ax if not a.endswith('knee')]
    mx=max(others,key=lambda a:ax[a]['at_cap_pct'])
    row=dict(k=k,ref=ref,ratio=ratio,sec=tr['seconds'],x=tr['displacement_m'][0],y=tr['displacement_m'][1],**{f'{s}_{tag}':ax[s+'_knee'][tag] for tag in ['rms_Nm','at_cap_pct'] for s in ['left','right']},other=mx,other_pct=ax[mx]['at_cap_pct'],sum_sq_Nm2=sum(a['rms_Nm']**2 for a in ax.values()),viol=rec['samples_outside_walk_limits'],events=tr['alternating_adjacent_forward_landings'],end=tr['termination_detail'])
    print(*(round(v,4) if isinstance(v,float) else v for v in row.values()),flush=True)
    return row,rec
if __name__=='__main__':
    audit.torch.set_num_threads(1)
    policy=audit.PPO.load(audit.POLICY,device='cpu')
    tests=[(k,1.2,r) for r in [1,.95,.9] for k in [0,.10,.20,.30,.05,.15,.25]]
    records=[]
    with (D/'sweep.csv').open('w',newline='') as f:
        for k,ref,ratio in tests:
            row,out=trial(k,ref,policy,ratio)
            if not records:
                writer=csv.DictWriter(f,fieldnames=row)
                writer.writeheader()
            records.append(out)
            writer.writerow(row);f.flush()
            (D/'sweep.json').write_text(json.dumps(dict(policy_sha256=audit.digest(audit.POLICY),source_sha256=audit.digest(SRC),tests=records),indent=2)+'\n')
