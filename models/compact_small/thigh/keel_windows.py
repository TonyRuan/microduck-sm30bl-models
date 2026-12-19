"""Open transverse lightening windows in the continuous all-printed centre keel."""
import sys,json
from pathlib import Path
import numpy as np
import manifold3d as md
import trimesh
from reinforce_shin import C,OUT,pp,output_mesh,mesh_solids,plane_seats

def close_mesh(s,ports):
    # Neutral-only tangencies between two booleans can form an unprintable
    # shared edge in float32 STL. Relieve that edge with a 0.12 mm local notch.
    for i in range(3):
        try:return output_mesh(s,ports)
        except RuntimeError:
            m=plane_seats(s.simplify(.065),ports)
            bad=np.flatnonzero(np.bincount(m.edges_unique_inverse)>2)
            if not len(bad):raise
            xyz=m.vertices[m.edges_unique[bad]].mean(axis=1)
            s-=md.Manifold.batch_boolean([md.Manifold.sphere(.12,16).translate(c) for c in xyz],md.OpType.Add)
    return output_mesh(s,ports)

def make(s,ports):
    def oval(x,z,rx,rz):
        return md.Manifold.cylinder(120,1,1,56,center=True).rotate([90,0,0]).scale([rx,1,rz]).translate([x,0,z])
    windows=[oval(*q) for q in [(-30,184,6.6,14),(-30,163,5.4,6),(-20,149,6.0,5.4),
                (-6,141.5,7.8,6.5),(13.7,140,8.6,7.6),(33.7,141.7,7.4,7.7),
                (48,151.7,6.5,9.0),(53.1,171.8,5.5,8.6)]]
    # Through-slots in the broad rear crossbar leave a diagonal pillar between
    # slots; both hip mounting pads and the central symmetry plane stay intact.
    for side in (-1,1):
        for y,ry in [(12,5.5),(28,5.2)]:
            slot=md.Manifold.cylinder(21,1,1,48,center=True).rotate([0,90,0]).scale([1,ry,6.5]).translate([-32,side*y,208])
            windows.append(slot)
    return s-md.Manifold.batch_boolean(windows,md.OpType.Add)
if __name__=='__main__':
    from reinforce_shin import pp
    j=json.loads((OUT/'placement.json').read_text());ports=[pp(j['joints'],p['joint'],p['local_port']) for p in j['links']['trunk']['ports']]
    p=Path(sys.argv[1]) if len(sys.argv)>1 else OUT/'STL/trunk.stl'
    dest=Path(sys.argv[2]) if len(sys.argv)>2 else OUT/'STL/trunk.stl'
    s=mesh_solids(trimesh.load_mesh(p));m=close_mesh(make(s,ports),ports);m.export(dest)
    print(m.volume,len(m.faces),m.is_volume,flush=True)
