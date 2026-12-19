from base import *
import trimesh as tm,fcl
def build(b):
    out=D/'parts'/('n'+str(b));out.mkdir(exist_ok=True)
    props={}
    for k in ['neck_front','neck_rear']:
        raw=tm.load(T/'model/assets'/(k+'.stl'))
        m=raw.copy();m.vertices[m.vertices[:,2]>260,0]+=b
        assert m.is_volume and m.body_count==1
        props[k]=dict(mass_g=orig[k]['mass_g']*m.volume/raw.volume,com_mm=m.center_mass,I_m2=m.moment_inertia/m.volume*1e-6)
        m.export(out/(k+'.stl'));m.convex_hull.apply_translation(-anchors('neck_pitch_link')*1e3).export(out/('col_'+k+'.stl'))
    save(out/'mass.json',props)
    return out
def audit_neck():
    import audit
    g=audit.CadGuard();sel=[i for i,k in enumerate(g.names)if k.startswith(('neck_pitch/','head_pitch/','neck_'))]
    def hits(b):
        out=build(b)
        for i in sel:
            k=g.names[i]
            if k.startswith('neck_') and '/' not in k:audit.replace(g,i,out/(k+'.stl'),np.eye(4))
            else:g.objects[i].setTransform(fcl.Transform(np.eye(3),shift(k,0,0,b)))
        a=set()
        for i in sel:
            for j in sel:
                k,t=g.names[i],g.names[j]
                if k.startswith('neck_pitch/') or k in ('neck_rear','neck_front'):
                    if t.startswith('head_pitch/') or (t.startswith('neck_pitch/') and '/'not in k):
                        if fcl.collide(g.objects[i],g.objects[j],g.request,fcl.CollisionResult()):a.add((k,t))
        return a
    ref=hits(0);print('old',sorted(ref));res={}
    for b in range(-4,25,2):
        a=hits(b);print(b,len(a-ref),sorted(a-ref)[:3]);res[b]=sorted(a-ref)
    save(D/'data/neck_check.json',res)
if __name__=='__main__':audit_neck()
