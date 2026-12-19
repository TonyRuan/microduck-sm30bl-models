"""Check nominal M3 joint screw lengths and driver paths in the actual full-body CAD."""
from pathlib import Path
import json
import numpy as np
import trimesh
import manifold3d as md
import fcl
from scipy.spatial.transform import Rotation

HERE=Path(__file__).resolve().parent
PROJECT=HERE.parents[2]/'compact_small'
GUARD=PROJECT/'walking/cad_guard'
OUT=PROJECT/'outputs'

def read(p):return json.loads(p.read_text())

def ports():
    layout=read(OUT/'frame/placement.json')
    for name,link in layout['links'].items():
        for p in link['ports']:yield name,p
    skins={'torso_left':'body_L','torso_right':'body_R','head_a':'head_R','head_b':'head_L','beak':'lower_bill','left_foot':'left_foot','right_foot':'right_foot'}
    for tag,p in layout['skin_ports'].items():yield skins[tag],p
    for row in read(OUT/'thigh/parts.json'):
        for p in row['ports']:
            xf=np.array(layout['joints'][p['joint']]['matrix'])
            sign=1 if p['port']=='fixed+' else -1
            yield row['name'],dict(joint=p['joint'],local_port=p['port'],normal=sign*xf[:3,0],holes=p['holes'])

def component(vertices,faces):
    shape=fcl.BVHModel()
    shape.beginModel(len(vertices),len(faces))
    shape.addSubModel(np.asarray(vertices,dtype=float,order='C'),np.asarray(faces,dtype=np.int32,order='C'))
    shape.endModel()
    return fcl.CollisionObject(shape)

class Station:
    def __init__(self):
        cfg=read(GUARD/'geometry.json')
        self.parts=cfg['components']
        self.names=[r['name'] for r in self.parts]
        with np.load(GUARD/'triangles.npz') as raw:
            self.solids=[component(raw[f'v{i}'],raw[f'f{i}']) for i in range(len(self.names))]
        self.bbox=np.array([p['corners_mm'] for p in self.parts])
        self.low=self.bbox.min(axis=1);self.high=self.bbox.max(axis=1)
        layout=read(OUT/'frame/placement.json')
        for i,name in enumerate(self.names):
            revision=HERE.parents[1]/'revisions'/(name.rsplit('/',1)[-1]+'.stl')
            if name.endswith('/F02_moving_fork'):
                revision=HERE.parents[1]/'servo/parts/F02_moving_fork.stl'
            if revision.is_file():
                mesh=trimesh.load_mesh(revision)
                if name.endswith('/F02_moving_fork'):
                    mesh.apply_transform(np.array(layout['joints'][name.split('/')[0]]['matrix']))
                self.low[i],self.high[i]=mesh.bounds
                self.solids[i]=component(mesh.vertices,mesh.faces)
    def hits(self,p,n,start,end,radius):
        d=end-start
        origin=p+(start+end)*.5*n
        tf=trimesh.geometry.align_vectors([0,0,1],n)
        tf[:3,3]=origin
        vertices=trimesh.creation.cylinder(radius,d,sections=40,transform=tf)
        probe=component(vertices.vertices,vertices.faces)
        low,high=vertices.bounds
        candidates=np.flatnonzero(np.min(np.minimum(self.high,high)-np.maximum(self.low,low),axis=1)>.0001)
        return [self.names[i] for i in candidates if fcl.collide(probe,self.solids[i],fcl.CollisionRequest(),fcl.CollisionResult())]

def main():
    station=Station();results=[]
    for name,p in ports():
        joint=p['joint'];port=p['local_port'];normal=np.array(p['normal'])
        for index,v in enumerate(p['holes']):
            point=np.array(v)
            row=dict(joint=joint,receiver=name,port=port,hole=index+1)
            for length in [8,8.5,9,10]:
                row[f'L{length}']=station.hits(point,normal,3.5-length,3.49,1.49)
            row['shank_slide']=station.hits(point,normal,5.17,13.15,2.84)
            row['long_head_entry']=station.hits(point,normal,5.17,120.,2.85)
            row['driver']=station.hits(point,normal,5.17,20.15,1.16)
            results.append(row)
    for attr in ['L8','L8.5','L9','L10','shank_slide','driver']:
        bad=[(r['joint'],r['receiver'],r['hole'],r[attr]) for r in results if r[attr]]
        print(attr,len(bad),bad[:3])
    assert len(results)==144
    (HERE/'bolt_access.json').write_text(json.dumps(results,indent=2)+'\n')

if __name__=='__main__':main()
