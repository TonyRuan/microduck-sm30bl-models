"""Restore the internal pelvis shear web inside the swept contour, preserving screw seats."""
from pathlib import Path
import argparse

import manifold3d as md
import numpy as np
import trimesh

from bridges import cuboid, cyl, mesh, pp
from layout import OUT, read
from verify import mesh_solids


def build(side,stock,negative,output):
    state=read(OUT/'placement.json')
    name=side+'_yaw_roll'
    base=mesh_solids(trimesh.load_mesh(OUT/state['links'][name]['mesh']))
    full=mesh_solids(trimesh.load_mesh(stock))
    boundary=np.load(negative)
    empty=mesh_solids(trimesh.Trimesh(vertices=boundary['vertices'],faces=boundary['faces']))
    bottom=100. if side=='left' else 140.
    slab=cuboid(np.array([-45.,-80.,bottom]),np.array([45.,80.,230.]))
    addition=(full^slab)-empty
    clear=[]
    for row in state['links'][name]['ports']:
        p=pp(state['joints'],row['joint'],row['local_port'])
        n=p['normal']
        for h in p['holes']:
            clear.extend((cyl(h-n*2,h+n*6,3.35,40),cyl(h+n*3.4,h+n*40,3.3,40)))
    solid=base+(addition-md.Manifold.batch_boolean(clear,md.OpType.Add))
    solid=max(solid.decompose(),key=lambda s:s.volume())
    for tol in [.03,.06,.01]:
        smooth=max(solid.simplify(tol).decompose(),key=lambda s:s.volume())
        part=mesh(smooth)
        part.update_faces(part.nondegenerate_faces(height=1e-9));part.remove_unreferenced_vertices()
        shell=max(part.split(only_watertight=False),key=lambda p:abs(p.volume))
        if not shell.is_watertight:trimesh.repair.fill_holes(shell)
        if shell.is_volume:
            shell.export(output)
            return
    raise ValueError(name+' web lost closure')


if __name__=='__main__':
    arg=argparse.ArgumentParser(description=__doc__)
    arg.add_argument('side',choices=['left','right'])
    arg.add_argument('uncarved_stock',type=Path)
    arg.add_argument('negative_npz',type=Path)
    arg.add_argument('output_stl',type=Path)
    args=arg.parse_args()
    build(args.side,args.uncarved_stock,args.negative_npz,args.output_stl)
