"""Produce an axially insertable front panel with FDM clearances for two bezels."""
from refine import *
import hashlib

def publish(st):
    stock=baseline('face')
    face=run(st);new=refine(face)
    parts=sorted(new.decompose(),key=lambda p:-p.volume())
    mesh=as_mesh(parts[0])
    assert len(parts)==1 and mesh.is_volume
    losses=[]
    for p in centers():
        land=pin(4.2,p,np.array([1.,0.,0.]),-.05,4.)
        losses.append(float((land^stock).volume()-(land^new).volume()))
    assert np.max(np.abs(losses))<.0001
    report=dict(name='face',parent='review_42/revisions/face.stl',raw_volume_mm3=stock.volume(),after_edge_mm3=face.volume(),
                new_volume_mm3=new.volume(),reduction_percent=100*(1-new.volume()/stock.volume()),trimmed_fragments_mm3=[],
                port_land_loss_mm3=losses,source_sha256=hashlib.sha256((PREV/'face.stl').read_bytes()).hexdigest())
    for kind in ('','print'):
        if kind:
            tf=transform_for('skin','face')
            mesh.apply_transform(tf);tf[:3,3]-=mesh.bounds[0];mesh.apply_translation(-mesh.bounds[0])
            report['local_to_print']=tf.tolist()
        path=HOME/('print_face.stl' if kind else 'face.stl')
        mesh.export(path)
        test=tm.load_mesh(path)
        assert test.is_volume and len(test.split(only_watertight=False))==1
        assert solid(test).status()==md.Error.NoError
        report[('print_' if kind else '')+'sha256']=hashlib.sha256(path.read_bytes()).hexdigest()
    out=HOME/'face.json';out.write_text(json.dumps(report,indent=2)+'\n')
    if '--publish' in sys.argv:
        import shutil
        for local,target in [('face.stl','face.stl'),('print_face.stl','print/face.stl'),('face.json','face.json')]:
            shutil.copy2(HOME/local,REVISIONS/target)
    print('OK',report['new_volume_mm3'],report['port_land_loss_mm3'])
if __name__=='__main__':publish(BooleanStation())
