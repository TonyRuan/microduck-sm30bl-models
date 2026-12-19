"""Fit head insertions, always starting from the frozen review_42 link solids."""
import hashlib
from layer import *
def dies(st):
    body=lambda name:st.body(st.names.index(name))
    c=baseline('head_carrier');y=baseline('head_yaw_roll')
    # Receiver assembly held still: mouth +X exit, aligning with the carrier's short edge.
    tools=[axial_cut(y,[1,0,0],body('mouth/'+k)) for k in ('F03_drive_cheek','moving_hardware','REF_SM30BL_horn')]
    # Roll is fixed: bare carrier exits down. Use the local contours of 1.5 mm slabs.
    tools.append(layered(y,[0,0,-1],c))
    # Clear a 0.042-mm tip on the outside shoulder of pitch, away from all hole lands.
    tip=md.Manifold.cube([2,2,1.65]).translate((31,3,324))
    return {'head_carrier':axial_cut(c,[0,0,1],body('head_roll/rear_plugs')),
            'head_yaw_roll':md.Manifold.batch_boolean(tools,md.OpType.Add),
            'head_pitch_yaw':cutter2()+tip}
def write_files(st,publish=False):
    info={}
    for name,cut in dies(st).items():
        stock=baseline(name);new=verify(name,stock,cut)
        mesh=as_mesh(new)
        item={'prior_mm3':stock.volume(),'updated_mm3':mesh.volume,'reduction_pct':(1-mesh.volume/stock.volume())*100}
        for kind in ('','print'):
            target=(REVISIONS if publish else HERE/'temp')/kind/(name+'.stl')
            if kind:
               mesh.apply_transform(transform_for('frame',name));mesh.apply_translation(-mesh.bounds[0])
            target.parent.mkdir(parents=True,exist_ok=True)
            mesh.export(target)
            check=tm.load_mesh(target)
            assert check.is_volume and len(check.split(only_watertight=False))==1,(target,check.is_volume)
            item[kind or 'assembled']={'sha256':hashlib.sha256(target.read_bytes()).hexdigest(),'faces':len(check.faces),'volume_mm3':check.volume,'bounds':check.bounds.tolist()}
            if not kind:
                body=solid(check);loss=[]
                assert body.status()==md.Error.NoError
                for k,p in ports():
                    if k!=name:continue
                    n=np.array(p['normal'])
                    for h in p['holes']:
                        die=pin(3.3,np.array(h),n,.01,3.49)
                        loss.append((die^stock).volume()-(die^body).volume())
                item['lost_contact_mm3']=loss
                assert len(loss)==8 and max(loss)<.001
        info[name]=item
    (HERE/('cuts.json' if publish else 'temp/cuts.json')).write_text(json.dumps(info,indent=2)+'\n')
if __name__=='__main__':write_files(BooleanStation(),'--publish' in sys.argv)
