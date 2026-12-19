"""Screen the visible MJCF meshes, including interfaces between moving links omitted by the simplified contact solver."""
from bench import *
import fcl
from collections import Counter
def group(name):
    if '__' in name:return name.split('__')[0]
    if name.startswith(('FL_','FR_','RL_','RR_')):return name.rsplit('_',1)[0] if 'sole' in name else '_'.join(name.split('_')[:2])
    return name
class Geometry:
    def __init__(self,kind):
        self.kind=kind
        m=self.m=mj.MjModel.from_xml_path(str(ROOT/kind/'scene.xml'))
        self.d=mj.MjData(m)
        self.ids=[];self.names=[];self.objects=[]
        local=[];size=[]
        for i in range(m.ngeom):
            g=m.geom(i)
            if g.group[0]!=2:continue
            t=m.geom_type[i];z=m.geom_size[i].copy()
            center=np.zeros(3)
            if t==mj.mjtGeom.mjGEOM_MESH:
                mesh=m.geom_dataid[i]
                v=m.mesh_vert[m.mesh_vertadr[mesh]:m.mesh_vertadr[mesh]+m.mesh_vertnum[mesh]].astype(float)
                f=m.mesh_face[m.mesh_faceadr[mesh]:m.mesh_faceadr[mesh]+m.mesh_facenum[mesh]].copy()
                geom=fcl.BVHModel()
                geom.beginModel(len(v),len(f));geom.addSubModel(v,f);geom.endModel()
                center=(v.max(0)+v.min(0))/2; z=np.ptp(v,axis=0)*.5
            elif t==mj.mjtGeom.mjGEOM_BOX:geom=fcl.Box(*(z*2))
            elif t==mj.mjtGeom.mjGEOM_SPHERE:geom=fcl.Sphere(z[0]);z=np.repeat(z[0],3)
            elif t==mj.mjtGeom.mjGEOM_CAPSULE:geom=fcl.Capsule(z[0],2*z[1]);z=np.array([z[0],z[0],z[0]+z[1]])
            else:continue
            self.ids.append(i);self.names.append(g.name or m.body(m.geom_bodyid[i]).name+'#'+str(i))
            self.objects.append(fcl.CollisionObject(geom));local.append(center);size.append(z)
        self.mid=np.array(local);self.half=np.array(size)
        self.pairs=np.array([(i,j) for j,b in enumerate(self.ids) for i,a in enumerate(self.ids[:j])
                             if m.geom_bodyid[a]!=m.geom_bodyid[b] and group(self.names[i])!=group(self.names[j])],int)
        self.request=fcl.CollisionRequest(num_max_contacts=1)
    def check(self,qpos):
        d=self.d;d.qpos[:]=qpos
        mj.mj_fwdPosition(self.m,d)
        r=d.geom_xmat[self.ids].reshape(-1,3,3);t=d.geom_xpos[self.ids]
        mid=t+np.einsum('nij,nj->ni',r,self.mid)
        h=np.einsum('nij,nj->ni',np.abs(r),self.half)
        a,b=self.pairs.T; pairs=self.pairs[np.all(h[a]+h[b]-np.abs(mid[a]-mid[b])>2e-6,1)]
        for i in np.unique(pairs):self.objects[i].setTransform(fcl.Transform(r[i],t[i]))
        return [(self.names[a],self.names[b]) for a,b in pairs if fcl.collide(self.objects[a],self.objects[b],self.request,fcl.CollisionResult())]

def inspect(kind,source,step,save=True):
    g=Geometry(kind);report={};path=Path(source)/kind
    for trial in ['stand','walk','fast','turn','push']:
        if not (path/(trial+'.npz')).exists():continue
        with np.load(path/(trial+'.npz')) as f:q=f['qpos'];time=f['t']
        hits=Counter();first={};bad=0
        indices=np.unique(np.r_[np.arange(0,len(q),step),len(q)-1])
        for idx in indices:
            issues=g.check(q[idx]);bad+=bool(issues)
            for pair in issues:
                name=' / '.join(pair);hits[name]+=1;first.setdefault(name,float(time[idx]))
        report[trial]={'sample_count':len(indices),'colliding_samples':bad,'hits':dict(hits),'first_s':first,'stride_control':step}
        print(kind,trial,len(indices),bad,hits.most_common(4),flush=True)
    if save:write(path/'geometry.json',report)
if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('kind');p.add_argument('--stride',type=int,default=1)
    p.add_argument('--source',type=Path,default=ROOT/'results');p.add_argument('--test',action='store_true')
    opts=p.parse_args();inspect(opts.kind,opts.source,opts.stride,not opts.test)
