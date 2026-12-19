"""Stage and verify both tilt-path clearances. Does not overwrite the published files."""
from tilt import *
def alternate(q,s):
 r,t=about([1,0,0],[4.86,s*18.,175.],s*min(11.,2.5*q))
 return r,t+np.array([0.,s*min(.528,.12*q),-q])
def relief(st,s,pad=.3):
 probe=Tilt(st,s)
 f=st.body(probe.B[2]);cuts=[]
 for ya,yb in [(7.49,17.5),(17.49,21.),(20.99,27.),(26.99,34.),(33.99,39.),(38.99,44.)]:
    band=md.Manifold.cube([30.,yb-ya,6.]).translate([-10.,ya if s>0 else -yb,173.8])
    part=f^band
    path=[]
    for q in np.arange(0.,6.26,.125):
        r,t=alternate(q,s)
        path.append(part.transform(np.c_[r.T,-r.T@t].tolist()))
    hull=md.Manifold.batch_hull(path)
    cutters=[hull.translate([u*pad,v*pad,w*pad]) for u in [-1,1] for v in [-1,1] for w in [-1,1]]
    cuts.append(md.Manifold.batch_hull(cutters))
 # The saddle's two shoulders approach the same corner at q~1.25 and 2.875.
 tap=md.Manifold.cube([1.65,2.4,1.7]).translate([17.75,17.65 if s>0 else -20.05,201.05])
 return md.Manifold.batch_boolean(cuts+[tap,tap.translate([-27.55,0.,0.])],md.OpType.Add)
def run(st,s):
 P=Tilt(st,s);key=st.names[P.a];f=key+'.stl';stock=solid(trimesh.load_mesh(D/'before_clearance'/f));tool=relief(st,s)
 pieces=sorted((stock-tool).decompose(),key=lambda b:-b.volume());main=pieces[0]
 pads=[]
 for name,p in ports():
    if name==st.names[P.a]:
        for h in p['holes']:
            pads.append((tool^pin(3.4,np.array(h),np.array(p['normal']),.001,3.49)).volume())
 print(s,stock.volume()-main.volume(),'pads',pads,'islands',[p.volume() for p in pieces[1:]],'removed bounds',(stock^tool).bounding_box(),flush=True)
 from publish import verify
 for tol in [.00005,.0002,.0006,.001]:
    as_mesh(main.simplify(tol)).export(D/'candidate'/f)
    try:obj=verify(D/'candidate'/f);break
    except AssertionError:continue
 else:raise ValueError('mesh')
 st.replace(P.a,solid(obj))
 samples=np.r_[0.,np.arange(.01,12.01,.05)];dist=np.array([P.evaluate(q,min(11.,2.5*q),min(.528,.12*q)) for q in samples])
 row=dict(side=s,removed_mm3=stock.volume()-main.volume(),largest_pad_overlap_mm3=max(pads),cut_bounds=(stock^tool).bounding_box(),islands=[p.volume() for p in pieces[1:]],minimum={})
 for q in [0.,.5,1.,2.,3.,4.,5.]:
    v=dist[samples>=q].min(axis=0)
    row['minimum'][str(q)]=v.tolist()
    print(q,v,flush=True)
 return row
if __name__=='__main__':
 st=FinalBench();out('tilt_relief.json',[run(st,s) for s in [1,-1]])
