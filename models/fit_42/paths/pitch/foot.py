"""Keep the ankle entry slot open all the way to the upper edge, unchanged sole."""
from cuts import *
from service_ports import box as mirrorbox
for side,s in [('left',1.),('right',-1.)]:
    name=side+'_foot'
    m=tm.load_mesh(ROOT/'review_42/revisions'/(name+'.stl'))
    b=solid(m)
    cut=mirrorbox(-61.72,-36.2,108.42,113.9,39.8,44.,s)
    seg=sorted((b-cut).decompose(),key=lambda x:-x.volume())
    new=seg[0]
    print(name,'removed',b.volume()-new.volume(),[k.volume() for k in seg[1:4]])
    losses=[]
    for k,p in ports():
        if k!=name:continue
        for h in p['holes']:
            ref=pin(3.30,np.array(h),np.array(p['normal']),.01,3.49)
            losses.append((b^ref).volume()-(new^ref).volume())
    assert max(losses)<.001 and b.volume()-new.volume()<150
    q=as_mesh(new)
    assert q.is_volume and q.body_count==1
    rev=R/'revisions'/(name+'.stl')
    q.export(rev)
    tf=transform_for('skin',name)
    q.apply_transform(tf);tf[:3,3]-=q.bounds[0];q.apply_translation(-q.bounds[0])
    output=rev.parent/'print'/rev.name
    q.export(output);pr=tm.load_mesh(output)
    assert pr.is_volume and pr.body_count==1
    doc=dict(name=name,bolt_seat_loss_mm3=losses,before_mm3=b.volume(),after_mm3=new.volume(),local_to_print=tf.tolist(),sha256=hashlib.sha256(rev.read_bytes()).hexdigest())
    rev.with_suffix('.json').write_text(json.dumps(doc,indent=2)+'\n')
