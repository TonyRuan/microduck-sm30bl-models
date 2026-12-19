from pathlib import Path
import sys, json, numpy as np, trimesh as tr, manifold3d as md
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
    p=r.to_mesh64(); return tr.Trimesh(p.vert_properties[:,:3],p.tri_verts)
def box(a,b):return M.cube(np.subtract(b,a)).translate(a)
def original(side): return tr.load_mesh(A/f'fit_42/revisions/head_{side}.stl')
def core(b,thickness=1.5):
    pts=np.asarray(b.vertices)
    h=ConvexHull(pts);eq=h.equations.copy();eq[:,3]+=thickness
    inside=np.mean(pts[h.vertices],axis=0)
    q=HalfspaceIntersection(eq,inside)
    return M.hull_points(q.intersections)
def design(side,d=1.50):
    sign=1 if side=='L' else -1
    m=original(side);stock=solid(m);s=core(original("R"),d).scale((1,-sign,1))
    keep=box((-44,-30,350),(26,30,435))
    mask=box((-34,25,377),(110,90,435)).scale((1,sign,1))
    if side=='L':
        keep+=box((13,27,350),(62,100,445))
        s=s.translate((0,-.32,0))
    cutter=s^(mask-keep)
    new=stock-cutter
    return stock,new,cutter
