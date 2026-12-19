from pathlib import Path
import json,numpy as np,trimesh as tr,manifold3d as md
D=Path(__file__).resolve().parent
ROOT=D.parents[1];A=ROOT/'agile_hardware'
read=lambda p:json.loads(Path(p).read_text())
parts={p['name']:p for p in read(ROOT/'fit_42/assembly/parts.json')}
masses={p['name']:p for p in read(A/'model/full.json')}
paths={k:A/g/'cad'/f'{k}.stl' for g in ['head','frame','joint'] for k in read(A/g/'mass.json')}
paths['face']=A/'model/face.stl'
def mesh(n):
 p=parts[n]; k=p['part']
 return tr.load_mesh(paths.get(k,ROOT/p['mesh'])).apply_transform(p['matrix'])
head=[n for n in masses if n in parts and masses[n]['body'].startswith(('head','mouth'))]
M=md.Manifold
def solid(m):
 r=M(md.Mesh64(np.asarray(m.vertices,dtype='float64',order='C').copy(),np.asarray(m.faces,dtype='uint64',order='C').copy()))
 assert r.status()==md.Error.NoError
 return r
def to_mesh(r):
 p=r.to_mesh64();return tr.Trimesh(p.vert_properties[:,:3],p.tri_verts)
def box(a,b):return M.cube(np.subtract(b,a)).translate(a)
def section(m,a,b): return np.array([[round(v,3) for v in r.position] for r in m.ray_cast(a,b)])
def motion(angle): return tr.transformations.rotation_matrix(np.radians(angle),[0,1,0],[44.8724876,72,366.976752])
if __name__=='__main__':
 for n in head:
   m=mesh(n);print(n,masses[n]['body'],np.round(m.bounds.ravel(),1),masses[n]['key'],parts[n]['part'])
