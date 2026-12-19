"""Trim only the panel perimeter crossing the head shell opening along +X."""
from tools_face import *
def run(st,offset=.33,level=130.01):
    stock=baseline('face')
    dies=[]
    M=tm.geometry.align_vectors([1,0,0],[0,0,1])
    for name in ['skin/head_L','skin/head_R']:
        piece=st.body(st.names.index(name))
        overhang=piece.trim_by_plane([1.,0,0],level)
        footprint=overhang.transform(M[:3].tolist()).project()
        profile=footprint.offset(offset,quality=24).simplify(.018)
        die=profile.extrude(45.).translate([0,0,111.])
        dies.append(die.transform(np.linalg.inv(M)[:3].tolist()))
    cutter=md.Manifold.batch_boolean(dies,md.OpType.Add)
    result=stock-cutter
    chunks=sorted(result.decompose(),key=lambda m:-m.volume())
    new=chunks[0]
    lost=stock^cutter
    print('old,new,pct',stock.volume(),new.volume(),100*(1-new.volume()/stock.volume()))
    print('extra islands',[q.volume() for q in chunks[1:5]])
    print('removed',[(round(k.volume(),2),np.round(k.bounding_box(),2)) for k in lost.decompose() if k.volume()>.25][:10])
    print('lands',[(float((pin(4.2,p,np.array([1.,0,0]),-.05,4.)^lost).volume())) for p in centers()])
    mesh=as_mesh(new);print('mesh',mesh.is_volume,mesh.bounds,len(mesh.faces))
    return new
