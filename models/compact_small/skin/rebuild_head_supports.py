"""Rebuild print-ready world head supports from registered motion-cleared stock.

Run with a separate output folder to compare against a released assembly.
Needs the existing joint, skin and placement output for exact keep-out surfaces.
"""
import argparse
import json
import sys
from pathlib import Path

import trimesh

import head_finish
import head_service
from head_braces import BASE,C
from verify import items_for


def rebuild(destination):
    state=json.loads((BASE/'placement.json').read_text())
    peers={it['name']:it for it in items_for(state['joints'])}
    names=('head_yaw_roll','head_carrier','head_pitch_yaw')
    # The output mesh path uses placement.json's relative STL subdirectory.
    for name in names:
        path=destination/state['links'][name]['mesh']
        path.parent.mkdir(parents=True,exist_ok=True)
    head_finish.BASE=destination
    head_service.BASE=destination
    for name in names:
        raw=trimesh.load_mesh(C/'reference/head_stiffener_stock'/(name+'.stl'))
        head_finish.finish(name,raw,state,list(peers.values()),6.9 if name=='head_yaw_roll' else 6.)
        head_service.fit(name,peers,state,extra_carrier_clearance=False)
        peers[name]['raw']=trimesh.load_mesh(destination/state['links'][name]['mesh'])
        peers[name]['corners']=trimesh.bounds.corners(peers[name]['raw'].bounds)
    # Final carriage relief references the already finished chain link.
    head_service.fit('head_carrier',peers,state,extra_carrier_clearance=True)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output_folder',type=Path)
    rebuild(parser.parse_args().output_folder)
