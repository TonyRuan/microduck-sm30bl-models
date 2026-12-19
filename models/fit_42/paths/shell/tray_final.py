"""Create minor rear tray relief and route its struts around the body insertion path."""
from tray_cut import *
from shapely.geometry import LineString

def add_strut(sign):
    def rect(x0,x1,y0,y1,z0,z1):
        return md.Manifold.cube([x1-x0,y1-y0,z1-z0]).translate([x0,y0,z0])
    # Fold the strut into the narrow gap between the 58 mm battery envelope
    # and the body return. Use broad shoulders in the unobstructed regions.
    lower=rect(-70.8,-62.8,30.5,38.7,157.5,164.3)
    upper=rect(-62.8,-56.4,29.45,39.2,181.8,189.5)
    link=md.Manifold.batch_hull([rect(-70.8,-59.,29.45,31.65,158.,163.5),
                                   rect(-64.,-52.,29.45,31.65,182.,188.)])
    result=lower+link+upper
    return result if sign>0 else result.mirror([0,1,0])

def arrange(st):
    _,stock,fixtures,L,R=setup(st)
    old=solid(stock)
    candidate=old+add_strut(1)+add_strut(-1)
    shell=as_mesh(candidate)
    cutters=[]
    for k,wall in [(32,L),(33,R)]:
        v=-np.array(DIR[k])
        # Trim only beyond the common contact sheet. The bearing plane at y=40.889
        # must remain available under each screw, including the outer contact ring.
        extra=.221
        curtain=sweep(shell,[wall],v,pitch=.12,margin=.22)
        no_face=curtain.translate(-v*extra)
        cutters.append(no_face)
    mask=cutters[0]+cutters[1]
    trimmed=candidate-mask
    pieces=sorted(trimmed.decompose(),key=lambda p:-p.volume())
    final=pieces[0].simplify(.0003)
    mesh=as_mesh(final)
    lands=land_set()
    report=dict(name='rear_tray',original_volume_mm3=old.volume(),new_volume_mm3=final.volume(),
            retained_original_mm3=(final^old).volume(),direction=[-1,0,0],before_seq=32,
            added_mm3=(final-old).volume(),removed_mm3=(old-final).volume(),change_pct=100*(final.volume()/old.volume()-1),
            islands_mm3=[p.volume() for p in pieces[1:] if p.volume()>.01],
            losses_mm3=[float((old^p).volume()-(final^p).volume()) for p in lands],
            valid=bool(mesh.is_volume),single_shell=len(mesh.split(only_watertight=False))==1)
    print(report,flush=True)
    mesh.export(HERE/'rear_tray.stl')
    (HERE/'rear_tray.json').write_text(json.dumps(report,indent=2)+'\n')
    return mesh

def replace(st,i,mesh):
    st.cache[i]=solid(mesh)
    st.low[i],st.high[i]=mesh.bounds
    st.solids[i]=component(mesh.vertices,mesh.faces)

def check_tray_route(st,tray):
    a=st.names.index('rear_tray'); replace(st,a,tray)
    checks={}
    shells=[st.names.index('skin/'+b) for b in ('body_L','body_R')]
    previous=prior_heads(32)
    fixed=[i for i,key in enumerate(st.names) if key.split('/')[0] in case(32)['fixed'] and (not key.endswith('_port_heads') or key in previous)]
    checks['before32']=search(st,[a],fixed,np.array([-1.,0.,0.]),pitch=.1)
    for k in [32,33]:
        b=shells[k-32]
        checks[k]=search(st,[b],[a],np.asarray(DIR[k]),pitch=.05)
    for k in [34,35,36]:
        ids=gather(st,case(k)['moving'])
        if k==34:
            ids=gather(st,case(k)['fixed'])
            v=-np.asarray(case(k)['direction'])
            # The validated step 34 moves the assembly containing the trunk
            # rearward. In the tray frame this is a forward shift of the neck.
            v=np.array([1.,0.,0.])
        else:v=np.asarray(DIR[k])
        checks[k]=search(st,ids,[a],v,pitch=.2)
    for q in checks.values():show(q)
    (HERE/'tray_paths.json').write_text(json.dumps(checks,indent=2)+'\n')

if __name__=='__main__':
    st=BooleanStation()
    tray=arrange(st)
    check_tray_route(st,tray)
