from pathlib import Path
import sys,numpy as np,json,trimesh as tr,manifold3d as md
from scipy.spatial import ConvexHull,HalfspaceIntersection
D=Path(__file__).resolve().parent
A=D.parents[1]
layout=json.loads((A/'compact_small/outputs/frame/placement.json').read_text())
M=md.Manifold
def solid(m):
    r=M(md.Mesh64(np.asarray(m.vertices,dtype='float64',order='C').copy(),np.asarray(m.faces,dtype='uint64',order='C').copy()))
    assert r.status()==md.Error.NoError
    return r
def to_mesh(r):
    p=r.to_mesh64();return tr.Trimesh(p.vert_properties[:,:3],p.tri_verts)
def box(a,b):return M.cube(np.subtract(b,a)).translate(a)
def original(key): return tr.load_mesh(A/f'fit_42/revisions/{key}.stl')
def port(key):
    p=layout['skin_ports'][{'head_L':'head_b','head_R':'head_a','lower_bill':'beak'}[key]]
    C,N,U,V=[np.array(p[k]) for k in ['center','normal','u','v']]
    keep=[box([-10,-10,-.1],[10,10,4.0]).transform(np.column_stack([U,V,N,C]))]
    keep+=[M.cylinder(22,5,5,32).transform(np.column_stack([U,V,N,pt-N])) for pt in p['holes']]
    if 'head' in key:
        sign=1 if key.endswith('L') else -1
        for z in (124.5,139):
            pt=(np.array([81.25,sign*31,z])+layout['official_trunk_shift_before_scaling'])*layout['scale']
            keep.append(box(pt-[8,6,6],pt+[1,6,6]))
    return keep
def section(m,a,b): return np.array([[round(v,3) for v in r.position] for r in m.ray_cast(a,b)])
