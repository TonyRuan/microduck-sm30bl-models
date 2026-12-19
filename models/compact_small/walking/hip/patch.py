"""Apply the hip CAD revision to a copy of the 42.3 cm MuJoCo release.

The standard 242-component CAD guard and all its original collision pairs are
retained. Only the fixed trunk mesh and its bounds are replaced.
"""
import argparse
import hashlib
import json
from pathlib import Path
import shutil
import sys
import xml.etree.ElementTree as ET

import numpy as np

HERE = Path(__file__).resolve().parent
SIM = HERE.parents[1] / 'simulation'


def install_guard(guard_dir):
    """Patch an existing copy of the release cad_guard directory in place."""
    guard_dir = Path(guard_dir)
    if guard_dir.resolve() == (SIM/'cad_guard').resolve():
        raise ValueError('Please supply a copy of the baseline CAD guard')
    cfg_file = guard_dir/'geometry.json'
    cfg = json.loads(cfg_file.read_text())
    ci = next(i for i,c in enumerate(cfg['components']) if c['name']=='trunk')
    with np.load(guard_dir/'triangles.npz') as original:
        arrays = dict(original)
    with np.load(HERE/'trunk_triangles.npz') as revised:
        arrays[f'v{ci}'], arrays[f'f{ci}'] = revised['v'], revised['f']
    # All material was subtracted; retaining the original unshrunk broad-phase
    # bounding box is conservative (contains the entire new mesh).
    np.savez_compressed(guard_dir/'triangles.npz', **arrays)
    cfg['trunk_relief_revision'] = json.loads((HERE/'relief.json').read_text())['result_sha256']
    cfg_file.write_text(json.dumps(cfg,separators=(',',':'))+'\n')


def HipCadGuard():
    """Construct a complete CAD guard with a revised trunk, without editing assets."""
    if SIM.is_dir() and str(SIM) not in sys.path:
        sys.path.insert(0,str(SIM))
    from cad_guard import CadGuard

    guard = CadGuard()
    ci = guard.names.index('trunk')
    with np.load(HERE/'trunk_triangles.npz') as revised:
        verts, faces = revised['v'], revised['f']
        bvh = guard.fcl.BVHModel()
        bvh.beginModel(len(verts),len(faces))
        bvh.addSubModel(verts,faces)
        bvh.endModel()
        guard.objects[ci] = guard.fcl.CollisionObject(bvh)
    return guard


def apply_to_model(model_dir):
    """Install revised visual and coarse hull, and update the rigid-body inertia."""
    model_dir = Path(model_dir)
    if model_dir.resolve() == (SIM/'model').resolve():
        raise ValueError('Please supply a copy of the baseline MuJoCo model')
    result = json.loads((HERE/'relief.json').read_text())
    target = model_dir/'assets/trunk.stl'
    old_hash = hashlib.sha256(target.read_bytes()).hexdigest()
    if old_hash not in (result['stock_sha256'], result['result_sha256']):
        raise ValueError('Unexpected trunk CAD source')
    for name in ('trunk.stl','col_trunk.stl'):
        shutil.copy2(HERE/name, model_dir/'assets'/name)
    cfg_path = model_dir/'parameters.json'
    cfg = json.loads(cfg_path.read_text())
    orig = np.array(cfg['neutral_root_cad_mm'])*.001
    body = result['resulting_body']
    cfg['rigid_bodies']['torso'] = body
    cfg['total_mass_kg'] = result['total_mass_kg']
    cfg['hip_saddle_running_relief'] = result['result_sha256']
    cfg_path.write_text(json.dumps(cfg,indent=2)+'\n')
    robot = ET.parse(model_dir/'robot.xml')
    torso = robot.find("./worldbody/body[@name='torso']/inertial")
    if torso is None:
        raise ValueError('Baseline torso inertia is missing')
    matrix = np.array(body['inertia_about_com_kg_m2'])
    vals = matrix[(0,1,2,0,0,1),(0,1,2,1,2,2)]
    torso.set('mass',str(body['mass_kg']))
    torso.set('pos',' '.join(f'{v:.15g}' for v in np.array(body['com_cad_m'])-orig))
    torso.set('fullinertia',' '.join(f'{v:.15g}' for v in vals))
    robot.write(model_dir/'robot.xml',encoding='utf-8',xml_declaration=True)


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--model-dir', type=Path)
    p.add_argument('--guard-dir', type=Path)
    args=p.parse_args()
    if not args.model_dir and not args.guard_dir:
        p.error('Specify --model-dir and/or --guard-dir')
    if args.model_dir:
        apply_to_model(args.model_dir)
    if args.guard_dir:
        install_guard(args.guard_dir)
