from pitch import *
from open_heads import as_mesh,pin
import hashlib
F2=tm.load_mesh(R/'servo/parts/F02_moving_fork.stl')
F3=tm.load_mesh(ROOT/'compact_small/outputs/joint/parts/F03_drive_cheek.stl')
def box(x1,x2,y1,y2,z1,z2):
    return md.Manifold.cube((x2-x1,y2-y1,z2-z1)).translate([x1,y1,z1])
def profile(side,stage,v=.45,angle=0):
    key=side+'_hip_'+stage
    T=np.array(layout['joints'][key]['matrix'])
    # convex extrusion of each step in the F02 and F03 profiles
    # coordinate x is transverse, y the mating-face normal, z along shaft
    lo,hi=-16.,55.
    shear=angle if side=='left' else -angle
    if stage=='roll':shear=0.
    D=np.array([shear,-1.,0.])
    if stage=='pitch' and angle==100:D=np.array([1 if side=='left' else -1,0.,0.])
    coat=[]
    for m,segments in [(F2,[-15.5,-9.25,7.65,24.,40.,47.]),(F3,[46.89,51.21])]:
        for a,b in zip(segments,segments[1:]):
            cell=solid(m)^box(-14,14,-13,26,a+.0001,b-.0001)
            vs=np.asarray(cell.to_mesh().vert_properties)[:,:3].astype(float)
            if not len(vs):continue
            offset=np.array(list(itertools.product([-v,v],repeat=3)))
            c=md.Manifold.hull_points(np.vstack([vs+p for p in np.vstack([offset,offset+70.*D])]))
            coat.append(c)
    group=md.Manifold.batch_boolean(coat,md.OpType.Add)
    # Until the fork is seated there must be no lip behind the mounting face.
    cut=group^box(-100,100,-100,24.0002,-18.,55.)
    return cut.transform(T[:3])
def design(side,v,angle):
    name=side+'_roll_pitch'
    src=ROOT/'review_42/revisions'/(name+'.stl')
    m=tm.load_mesh(src);b=solid(m)
    roll=profile(side,'roll',v)
    pitch=profile(side,'pitch',v,angle)
    final=(b-roll)-pitch
    segments=sorted(final.decompose(),key=lambda s:-s.volume())
    piece=segments[0]
    lost=[]
    for p in layout['links'][name]['ports']:
        for h in p['holes']:
            ref=pin(3.30,np.array(h),np.array(p['normal']),.01,3.49)
            lost.append((b^ref).volume()-(piece^ref).volume())
    report=dict(name=name,allowance_mm=v,shear=angle,before=b.volume(),after=piece.volume(),
                reduction_percent=100*(1-piece.volume()/b.volume()),roll_cut_mm3=(roll^b).volume(),pitch_cut_mm3=(pitch^b).volume(),
                removed_islands_mm3=[p.volume() for p in segments[1:] if p.volume()>.001],bolt_seat_loss_mm3=lost)
    print(name,v,angle,round(report['reduction_percent'],2),round(report['roll_cut_mm3'],2),round(report['pitch_cut_mm3'],2),max(lost),report['removed_islands_mm3'][:4],flush=True)
    return piece,report
def publish(s,doc):
    name=doc['name']
    assert max(doc['bolt_seat_loss_mm3'])<.002
    rev=R/'revisions'/(name+'.stl')
    for tol in [.0002,.001,.003,.008,.015,.025]:
        m=as_mesh(s.simplify(tol))
        m=max(m.split(only_watertight=False),key=lambda q:q.volume)
        if not m.is_volume:continue
        m.export(rev)
        q=tm.load_mesh(rev)
        if not q.is_volume or q.body_count!=1:continue
        tf=transform_for('frame',name)
        q.apply_transform(tf);tf[:3,3]-=q.bounds[0];q.apply_translation(-q.bounds[0])
        output=rev.parent/'print'/rev.name
        q.export(output)
        pr=tm.load_mesh(output)
        if pr.is_volume and pr.body_count==1:break
    else:raise ValueError('mesh failure')
    doc.update(sha256=hashlib.sha256(rev.read_bytes()).hexdigest(),local_to_print=tf.tolist(),simplify_mm=tol)
    rev.with_suffix('.json').write_text(json.dumps(doc,indent=2)+'\n')
if __name__=='__main__':
    for a in ([float(sys.argv[1])] if len(sys.argv)>1 else [0,.35,.7,1.,1.5,2.,4.,100]):
        for side in ['left','right']:
            s,doc=design(side,.45,a)
            if '--export' in sys.argv:publish(s,doc)
