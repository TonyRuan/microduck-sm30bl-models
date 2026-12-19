from tray_final import *
from check import publish
from assembly_checks import covers
import shutil

def config(st):
    index=st.names.index('rear_tray')
    source=HERE/'rear_tray.stl'
    mesh=trimesh.load_mesh(source if source.exists() else REVISIONS/'rear_tray.stl');replace(st,index,mesh)
    return index,mesh

def sample_battery(st,index):
    data=read(OUT/'tray/tray.json')
    box=as_mesh(md.Manifold.cube(data['cargo_size_xyz_mm']).translate(data['cargo_min_mm']))
    idx=len(st.names)
    st.names.append('28x58x90 sample')
    st.solids.append(component(box.vertices,box.faces))
    st.low=np.vstack((st.low,box.bounds[0]));st.high=np.vstack((st.high,box.bounds[1]))
    st.cache[idx]=solid(box)
    result={}
    result['from_above_before_mount']=search(st,[idx],[index],np.array([0.,0.,1.]),pitch=.1)
    result['from_above_after_mount']=test(st,[st.names[idx]],np.array([0.,0.,1.]),pitch=.1)
    result['rear_entry_before32']=test(st,[st.names[idx]],np.array([-1.,0.,0.]),['rear_tray','skin/body_L','skin/body_R'],pitch=.1)
    for seq in (32,33):
        target=st.names.index('skin/'+case(seq)['moving'][0])
        result[seq]=search(st,[target],[idx],np.asarray(DIR[seq]),pitch=.1)
    for k,q in result.items():
        print('battery',k,[(key,t['enter'],t['exit']) for key,t in q['contacts'].items()],flush=True)
    return result

def publish_tray(report):
    origin=HERE/'rear_tray.stl';dst=REVISIONS/origin.name
    assert report['valid'] and report['single_shell'] and max(abs(k) for k in report['losses_mm3'])<.001
    stock=trimesh.load_mesh(origin)
    T=transform_for('tray','rear_tray')
    stock.apply_transform(T);T[:3,3]-=stock.bounds[0];stock.apply_translation(-stock.bounds[0])
    filename=REVISIONS/'print'/origin.name
    stock.export(filename)
    after=trimesh.load_mesh(filename);assert after.is_volume and len(after.split(only_watertight=False))==1
    shutil.copyfile(origin,dst)
    report['local_to_print']=T.tolist();report['sha256']=hashlib.sha256(dst.read_bytes()).hexdigest()
    dst.with_suffix('.json').write_text(json.dumps(report,indent=2)+'\n')

if __name__=='__main__':
    st=BooleanStation()
    a,tray=config(st)
    screw=covers(st)
    print('screw',screw,flush=True)
    data=sample_battery(st,a)
    (HERE/'tray_check.json').write_text(json.dumps(dict(screws=screw,sample=data),indent=2)+'\n')
    report=read(HERE/'rear_tray.json')
    paths=read(HERE/'tray_paths.json')
    for row in paths.values():
        assert all(p['exit']<=0. and p['peak_sample_mm3']<1e-4 for p in row['contacts'].values())
    assert not any(p['contacts_mm3'] or p['head_entry_mm3'] for p in screw if p['name']=='rear_tray')
    if '--publish' in sys.argv:publish_tray(report)
