from common import *
def core(m,thickness):
    pts=np.asarray(m.vertices)
    h=ConvexHull(pts);eq=h.equations.copy();eq[:,3]+=thickness
    return M.hull_points(HalfspaceIntersection(eq,np.mean(pts[h.vertices],axis=0)).intersections)
def rounded(a,b,r=3):
    x,y,z=np.subtract(b,a)
    return md.CrossSection.square([x-2*r,y-2*r]).offset(r,md.JoinType.Round,quality=32).extrude(z).translate(np.add(a,(r,r,0)))
def cut(key):
    if key=='lower_bill':
        tools=[rounded((87,-61,334),(132,61,345),5)]
        for y,Y in [(-58,-20),(-18,18),(20,58)]:
            tools.append(rounded((94,y,330.65),(131,Y,338),4))
        return tools
    sign=1 if key=='head_L' else -1
    dome=core(original('head_R'),1.25).scale((1,-1,1)).translate((0,-.32 if sign==1 else 0,0))
    dome^=box((-40,4,373),(116,79,430))
    dome-=box((21,34,370),(61,100,430)) if sign==1 else box((-36,0,365),(1,28,430))
    tools=[dome]
    for y,Y in [(4,22),(24,41)]:
        tools.append(rounded((102,y,346.05),(124,Y,350)))
    for x,X,ys in [(-14,16,[34,44]),(65,107,[38.3,48.5,58.7])]:
        for y in ys:
            tools.append(rounded((x,y-3.5,358),(X,y+3.5,430),3.45))
    return [c.scale((1,sign,1)) for c in tools]
def build(key,angle=45):
    base=original(key);o=solid(base)
    c=M.batch_boolean(cut(key),md.OpType.Add)
    parts=(o-c).decompose();print(key,len(parts),[round(p.volume(),2) for p in parts][:10],flush=True)
    dist=[c.min_gap(p,30) for p in port(key)]
    r=max(parts,key=lambda p:p.volume())
    m=to_mesh(r);m.export(D/f'cad/{key}.stl');m=tr.load_mesh(D/f'cad/{key}.stl')
    valid=solid(m)
    if key=='lower_bill':
        rot=np.array(json.loads((A/f'fit_42/revisions/{key}.json').read_text())['local_to_print'])[:3,:3]
    else:
        rot=tr.transformations.rotation_matrix(np.radians(-angle if key=='head_L' else angle),[1,0,0])[:3,:3]
    X=np.eye(4);X[:3,:3]=rot;X[:3,3]=-(m.vertices@rot.T).min(0)
    pr=m.copy().apply_transform(X)
    pr.export(D/f'print/{key}.stl')
    b=tr.load_mesh(D/f'print/{key}.stl')
    report=dict(assembly_to_print=X.tolist(),base_mm3=base.volume,result_mm3=m.volume,
          extents_print_mm=b.extents.tolist(),cad_volume=m.is_volume,print_volume=b.is_volume,
          components=[len(s.split(only_watertight=False)) for s in (m,b)],excess_mm3=(valid-o).volume(),
          cut_to_protected_min_mm=dist,
          protected_change_mm3=[((o^p)-(valid^p)).volume() for p in port(key)])
    print(key,report,flush=True)
    (D/f'stats/{key}_check.json').write_text(json.dumps(report,indent=2)+'\n')
if __name__=='__main__':
    for key in sys.argv[1:] or ['lower_bill','head_L','head_R']:
        build(key)
