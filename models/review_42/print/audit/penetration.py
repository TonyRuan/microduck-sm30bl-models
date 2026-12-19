"""Confirm selected collisions by positive Boolean common volume (in mm3)."""
import json
from pathlib import Path
import numpy as np
import trimesh
import manifold3d as md
from open_heads import solid
from join import HERE,Station,gather
from bolt_access import GUARD,read,OUT
class BooleanStation(Station):
    def __init__(self):
        super().__init__()
        self.raw=np.load(GUARD/'triangles.npz')
        self.cache={}
    def mesh(self,i):
        name=self.names[i]
        revision=HERE.parents[1]/'revisions'/(name.rsplit('/',1)[-1]+'.stl')
        if name.endswith('/F02_moving_fork'):
            revision=HERE.parents[1]/'servo/parts/F02_moving_fork.stl'
        if revision.is_file():
            mesh=trimesh.load_mesh(revision)
            if name.endswith('/F02_moving_fork'):
                mesh.apply_transform(np.array(read(OUT/'frame/placement.json')['joints'][name.split('/')[0]]['matrix']))
        else:mesh=trimesh.Trimesh(self.raw[f'v{i}'],self.raw[f'f{i}'])
        return mesh
    def body(self,i):
        if i not in self.cache:
            s=solid(self.mesh(i))
            assert s.status()==md.Error.NoError,self.names[i]
            self.cache[i]=s
        return self.cache[i]
    def inspect(self,trial,step):
        A=gather(self,trial['moving']);B=gather(self,trial['fixed'])
        delta=step*np.array(trial['direction'])
        lo,hi=self.low[A]+delta,self.high[A]+delta
        possible=np.all(np.minimum(hi[:,None,:],self.high[B])-np.maximum(lo[:,None,:],self.low[B])>.0001,axis=2)
        records=[]
        for i,j in zip(*np.where(possible)):
            a=A[i];b=B[j]
            obj=self.body(a).translate(delta.tolist())^self.body(b)
            volume=obj.volume()
            if volume>.01:
                records.append(dict(mm3=round(volume,4),a=self.names[a],b=self.names[b],bbox_mm=list(obj.bounding_box())))
        return sorted(records,key=lambda e:-e['mm3'])

if __name__=='__main__':
    st=BooleanStation()
    trials=read(HERE/'routes.json')
    results=[]
    for i in [20,13,16,17,18,19,2,4,6,30,32,33,35,36,29,22,25,26,27,28]:
        row=next(k for k in trials if k['seq']==i)
        if row['route']:continue
        for step in (0,1.,3.,8.,15.,25.,40.,55.,75.,100.):
            d=st.inspect(row,step)
            if d:
                print(i,step,round(sum(v['mm3'] for v in d),3),d[0]['a'],d[0]['b'],flush=True)
                results.append(dict(seq=i,step_mm=step,hits=d))
                if step and d[0]['mm3']>10:break
    (HERE/'axial_overlap.json').write_text(json.dumps(results,indent=2)+'\n')
