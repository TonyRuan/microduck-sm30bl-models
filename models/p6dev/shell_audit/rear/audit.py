"""Independent rear crown audit. Assembly frame in mm. No source is modified."""
from pathlib import Path
import sys
D=Path(__file__).resolve().parent
P=D.parents[1]
sys.path.insert(0,str(P.parent/'agile_hardware/head'))
from build import original,core,cut,box,solid,to_mesh,md,tr,np,json
M=md.Manifold
def zone():
    return box([-36.,3.,373.],[-4.,28.,430.])
def correct_dome(tools):
    adjusted=tools.copy()
    adjusted[0]=adjusted[0]-(zone()-core(original('head_L'),1.25))
    return adjusted
def patch():
    return solid(original('head_L'))^(zone()-core(original('head_L'),1.25))
def roofvals(m,x,y):
    return [h.position[2]for h in m.ray_cast((x,y,374.),(x,y,425.))]
def build():
    a=solid(original('head_L'))
    t=cut('head_L')
    def model(ls):return max((a-M.batch_boolean(ls[:3],md.OpType.Add)).decompose(),key=lambda p:p.volume())
    old=model(t);new=model(correct_dome(t))
    assert new.genus()==old.genus()-1
    cells=[(-25.,12.),(-15.,9.),(-21.,21.),(-33.,15.)]
    scans=[]
    for x,y in cells:
        scans.append(dict(x=x,y=y,fit42=roofvals(a,x,y),old=roofvals(old,x,y),new=roofvals(new,x,y)))
    req=box([-32.,4.01,382.],[-7.,25.,420.])
    C=patch()
    missing=(new^req).project().area()-(old^req).project().area()
    before=solid(tr.load(P/'P6C/P6/simulation/assets/head_L.stl'))
    row=dict(zone=list(zone().bounding_box()),cut_source='agile_hardware/head/build.py:cut',fit='fit_42/revisions/head_L.stl',old_volume=old.volume(),new_volume=new.volume(),delta_mm3=new.volume()-old.volume(),genus_old=old.genus(),genus_new=new.genus(),new_outside_fit42_signed_mm3=(new-a).volume(),lost_stock_signed_mm3=(old-new).volume(),projection_area_restored_mm2=missing,p6c_rays=[roofvals(before,*v)for v in cells],rays=scans)
    for k,m in [('stock',new),('overlap_patch',C)]:
        me=to_mesh(m)
        trquant=tr.load(tr.util.wrap_as_stream(me.export(file_type='stl')),file_type='stl')
        assert trquant.is_volume and trquant.body_count==1
        row[k+'_stl_roundtrip']={'volume_mm3':trquant.volume,'genus':1-trquant.euler_number//2}
    return row,C
def verify(g,c):
    from cadcheck import make,fcl
    m=to_mesh(c)
    obj=make(m.vertices,m.faces)
    lo,hi=m.bounds
    q=np.zeros(15)
    from itertools import product
    tested={}
    for nd,res in [(9,0),(8,.1),(10,.2),(7,.5)]:
        ids=[i for i,j in enumerate(g.node)if j==nd and g.names[i]!='head_L']
        l=np.array([g.raw[i][2].min(0)for i in ids]);h=np.array([g.raw[i][2].max(0)for i in ids])
        origin=(l+h)/2;half=(h-l)/2
        axes=list(range(min(9,nd),max(9,nd)))
        sets=[]
        for j in axes:
            a,b=np.rad2deg(g.lim[j])
            sets.append(np.linspace(a,b,round((b-a)/res)+1))
        samples=0;checked=0;collisions=0;best=float('inf');case=None
        for angles in product(*sets):
            samples+=1
            q[axes]=np.deg2rad(angles)
            r,t=g.fk(q);r=r[0];t=t[0]
            A=r[9].T@r[nd];v=r[9].T@(t[nd]-t[9]);x=origin@A.T+v;y=half@np.abs(A).T
            lower=(np.maximum(0,np.maximum(x-y-hi,lo-x-y))**2).sum(1)**.5
            for ix in np.argsort(lower):
                if lower[ix]>best:break
                i=ids[ix];o=g.objects[i];o.setTransform(fcl.Transform(A,v))
                d=fcl.distance(o,obj,fcl.DistanceRequest(),fcl.DistanceResult())
                if d<1e-6:collisions+=1
                checked+=1
                if d<best:best=float(d);case=[g.names[i],angles]
        tested[str(nd)]=dict(samples=samples,objects=len(ids),distance_queries_after_pruning=checked,intersections=collisions,min_gap_mm=best,case=case,step_deg=res)
    return tested
if __name__=='__main__':
    row,c=build();print(row,flush=True)
    H=P/'alltop/P6G_Sim/P6'
    sys.path.insert(0,str(H/'geom'))
    from cadcheck import Guard
    g=Guard(H/'simulation/seat.xml')
    row['neighbors']=verify(g,c)
    print(row['neighbors'])
    (D/'audit.json').write_text(json.dumps(row,indent=2,default=lambda v:v.tolist())+'\n')
