from sweep import *
def layered(stock,d,cut,buff=.35,step=1.5):
    M=tm.geometry.align_vectors(np.array(d)/np.linalg.norm(d),[0,0,1])
    ref=stock.transform(M[:3].tolist());shape=cut.transform(M[:3].tolist())
    b=ref.bounding_box();upper=b[5]+2
    x,y,z,X,Y,Z=shape.bounding_box();lo=z-.01
    q=[]
    for n,a in enumerate(np.arange(lo,min(upper,Z),step)):
        top=a+step
        limit=md.Manifold.cube([X-x+5,Y-y+5,top-a]).translate((x-2,y-2,a))
        part=shape^limit
        if part.is_empty(): continue
        sec=part.project().offset(buff+.04,quality=12).simplify(.03)
        q.append(sec.extrude(upper-a+buff).translate([0,0,a-buff]))
    die=md.Manifold.batch_boolean(q,md.OpType.Add)
    return die.transform(np.linalg.inv(M)[:3].tolist())
