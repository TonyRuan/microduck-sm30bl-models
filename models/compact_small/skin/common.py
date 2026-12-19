"""Preserve the original millimetre surface coordinates while refitting the interior."""
from pathlib import Path
import json
import numpy as np
import trimesh
import manifold3d as mf
from scipy.spatial import ConvexHull, HalfspaceIntersection
from functools import lru_cache

ROOT=Path(__file__).resolve().parents[2]
OUT=ROOT/'compact_small/outputs/skin'
SRC=ROOT/'sources/microduck'
VIS=json.loads((SRC/'neutral-geometry.json').read_text())['visual_parts']
PLACEMENT=json.loads((OUT.parent/'frame/placement.json').read_text())
S=PLACEMENT['scale']
FLOOR=PLACEMENT['official_trunk_shift_before_scaling'][2]
M=mf.Manifold

@lru_cache(None)
def src_mesh(name):
    row=next(r for r in VIS if r['mesh']==name)
    m=trimesh.load_mesh(SRC/'assets'/(name+'.stl'))
    m.apply_scale(1000)
    m.apply_transform(np.asarray(row['matrix']))
    return m

def manifold(m):
    return M(mf.Mesh64(np.asarray(m.vertices,dtype='float64',order='C').copy(),
                       np.asarray(m.faces,dtype='uint64',order='C').copy()))

def tri(m):
    t=m.to_mesh64()
    return trimesh.Trimesh(t.vert_properties[:,:3], t.tri_verts)

@lru_cache(None)
def src(name):
    return manifold(src_mesh(name))

def box(lo,hi):
    return M.cube(np.asarray(hi)-lo).translate(lo)

def cyl(a,b,r,segments=36,r2=None):
    a=np.asarray(a,dtype=float);b=np.asarray(b,dtype=float);v=b-a
    u=v/np.linalg.norm(v); rot=trimesh.geometry.align_vectors((0,0,1),u)
    rot[:3,3]=a
    return M.cylinder(np.linalg.norm(v),r,r if r2 is None else r2,segments).transform(rot[:3])

def rod(a,b,r):
    return M.batch_hull([M.sphere(r,20).translate(a),M.sphere(r,20).translate(b)])

def world(m):
    return m.translate([0,0,FLOOR]).scale(S)

def native(p):
    return np.array(p)/S-[0,0,FLOOR]

def to_world(p):
    return (np.array(p)+[0,0,FLOOR])*S

def fused(items):
    return M.batch_boolean(list(items),mf.OpType.Add)

def main_component(solid,minvol=.003):
    pieces=sorted(solid.decompose(),key=lambda m: m.volume(),reverse=True)
    if not pieces: raise ValueError('empty part')
    return pieces[0]

def contained_core(names,thickness):
    pts=np.vstack([src_mesh(n).vertices for n in names])
    convex=ConvexHull(pts); hull=pts[convex.vertices]
    normals=np.vstack([trimesh.creation.icosphere(subdivisions=3).vertices,np.eye(3),-np.eye(3)])
    # These planes only remove buried stock from the inside, never replace exterior faces.
    offsets=(hull @ normals.T).max(axis=0)-thickness/S
    eq=np.column_stack((normals,-offsets))
    inner=HalfspaceIntersection(eq,hull.mean(axis=0)).intersections
    return M.hull_points(inner)

def keep_edge(solid, core, protect=None):
    if protect is not None: core=core-protect
    return main_component(solid-core)
