"""Verify the full lateral translation with prior port heads, plugs, and jaw parts."""
from trim import *
from bolt_access import component
import fcl
from join import label
import shutil

def prior_heads(seq):
    labels={'fixed+':'fixed_positive','fixed-':'fixed_negative','moving':'moving'}
    return [p['joint']+'/'+labels[p['port']]+'_port_heads' for p in read(AUDIT/'order.json') if p['seq']<seq]

def stage_mesh(st,i):
    name=st.names[i]
    source=HERE/(name.split('/')[-1]+'.stl')
    return trimesh.load_mesh(source) if name.startswith('skin/') and source.exists() else st.mesh(i)

def transit(st,seq):
    k=case(seq)
    name=k['moving'][0];row=read(HERE/(name+'.json'))
    a=st.names.index('skin/'+name); v=np.array(row['direction'])
    heads=prior_heads(seq)
    mesh=stage_mesh(st,a);obj=component(mesh.vertices,mesh.faces)
    r=mouth_transform(row['angle_deg'])
    step_mm=.10; n=np.arange(.025,180.,step_mm)
    candidates=[];contacts={}
    for i,key in enumerate(st.names):
        if label(key) not in k['fixed'] or (key.endswith('_port_heads') and key not in heads):continue
        if np.any(st.high[i]<mesh.bounds[0]+np.minimum(v*180,0)-62) or np.any(st.low[i]>mesh.bounds[1]+np.maximum(v*180,0)+62):continue
        other=stage_mesh(st,i)
        if st.parts[i]['motion']=='mouth':other.apply_transform(r)
        low,high=other.bounds;test=component(other.vertices,other.faces)
        sel=n[np.all(np.minimum(mesh.bounds[1]+v*n[:,None],high)-np.maximum(mesh.bounds[0]+v*n[:,None],low)>.000001,axis=1)]
        if len(sel)==0:continue
        candidates.append(key)
        bad=[]
        for t in sel:
            obj.setTranslation(v*t)
            if fcl.collide(obj,test,fcl.CollisionRequest(),fcl.CollisionResult()):
                bad.append(t)
        if bad:
            A=solid(mesh);B=solid(other)
            examples=[]
            for s in np.unique(np.linspace(0,len(bad)-1,min(9,len(bad))).astype(int)):
                t=bad[s];data=A.translate(v*t)^B
                if data.volume()>1e-11:examples.append(dict(step=float(t),mm3=float(data.volume()),bbox_mm=list(data.bounding_box())))
            contacts[key]=dict(count=len(bad),first=float(bad[0]),last=float(bad[-1]),examples=examples)
    print(seq,'contacts',[(key,q['first'],q['last'],max((j['mm3'] for j in q['examples']),default=0)) for key,q in contacts.items()],flush=True)
    return dict(seq=seq,pitch_lateral_mm=step_mm,range_lateral_mm=[float(n[0]),float(n[-1])],candidates=candidates,contacts=contacts)

def swing(st):
    bodies=[i for i,row in enumerate(st.parts) if row['motion']=='mouth']
    fixed=[st.names.index('skin/'+shell) for shell in ('head_R','head_L')]
    contact={}
    for a in bodies:
        mesh=stage_mesh(st,a)
        moving=component(mesh.vertices,mesh.faces)
        for b in fixed:
            shell=stage_mesh(st,b);body=component(shell.vertices,shell.faces)
            for deg in np.linspace(0,DEG,201):
                T=mouth_transform(deg)
                moving.setTransform(fcl.Transform(T[:3,:3],T[:3,3]))
                if fcl.collide(moving,body,fcl.CollisionRequest(),fcl.CollisionResult()):
                    hit=solid(mesh).transform(T[:3].tolist())^solid(shell)
                    key=st.names[a]+' → '+st.names[b]
                    if not key in contact or contact[key]['mm3']<hit.volume():
                        contact[key]=dict(deg=float(deg),mm3=float(hit.volume()),bbox_mm=list(hit.bounding_box()) if hit.volume()>0 else None)
    print('swing',contact,flush=True)
    return dict(moving=[st.names[i] for i in bodies],fixed=[st.names[i] for i in fixed],range_deg=[0,DEG],pitch_deg=.1,contacts=contact)

def publish(name):
    orig=HERE/(name+'.stl')
    data=read(orig.with_suffix('.json'))
    assert data['volume'] and data['single_shell'] and max(abs(x) for x in data['port_losses_mm3'])<.001
    path=REVISIONS/orig.name
    shutil.copyfile(orig,path)
    data['sha256']=hashlib.sha256(path.read_bytes()).hexdigest()
    mesh=trimesh.load_mesh(path)
    T=transform_for('skin',name)
    mesh.apply_transform(T)
    T[:3,3]-=mesh.bounds[0]
    mesh.apply_translation(-mesh.bounds[0])
    data['local_to_print']=T.tolist()
    dst=REVISIONS/'print'/orig.name
    mesh.export(dst)
    after=trimesh.load_mesh(dst)
    assert after.is_volume and len(after.split(only_watertight=False))==1,name
    path.with_suffix('.json').write_text(json.dumps(data,indent=2)+'\n')

if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('--publish',action='store_true')
    parser.add_argument('seq',nargs='*',type=int,default=[32,33,35,36])
    args=parser.parse_args()
    st=BooleanStation()
    solution={};checks={}
    for k in args.seq:
        name=case(k)['moving'][0]
        row=read(HERE/(name+'.json'));q=transit(st,k)
        solution[k]=dict(d=row['direction'])
        if k>33:solution[k]['mouth_deg']=row['angle_deg']
        checks[k]=q
        (HERE/(name+'_check.json')).write_text(json.dumps(q,indent=2)+'\n')
    if 35 in args.seq or 36 in args.seq:
        summary=swing(st)
        (HERE/'mouth_check.json').write_text(json.dumps(summary,indent=2)+'\n')
    if args.publish:
        for k in args.seq:
            name=case(k)['moving'][0]
            assert not checks[k]['contacts'],name
            publish(name)
        (HERE/'solution.json').write_text(json.dumps(solution,indent=2)+'\n')
