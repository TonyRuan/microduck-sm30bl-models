"""Measure the published zero pose and the previous custom assembly in their native mm frames."""
import json
from pathlib import Path
import hashlib
import numpy as np
import trimesh

ROOT = Path(__file__).resolve().parents[2]
C = ROOT / 'compact_small'
OUT = C / 'outputs'
NATIVE = ROOT / 'sources/microduck'
ID = np.eye(4)
COLORS = {
    'shell': [.86,.84,.78], 'dark': [.20,.24,.26], 'feet': [.87,.57,.19],
    'bill': [.94,.58,.15], 'glass': [.18,.29,.32], 'metal': [.59,.65,.67],
    'limb': [.37,.52,.51], 'trim': [.67,.72,.71]
}

def configuration_sha256(items):
    """Fingerprint the fitted body meshes, neutral transforms and joint axes."""
    digest=hashlib.sha256()
    keys=('name','part','motion','matrix','mesh')
    records=[{k:p[k] for k in keys} for p in items]
    digest.update(json.dumps(records,sort_keys=True).encode())
    for rel in sorted({p['mesh'] for p in items}):
        digest.update(rel.encode())
        with (ROOT/rel).open('rb') as stream:
            digest.update(hashlib.file_digest(stream,'sha256').digest())
    joint_layout=json.loads((OUT/'frame/placement.json').read_text())['joints']
    digest.update(json.dumps(joint_layout,sort_keys=True).encode())
    return digest.hexdigest()

def source_color(name):
    if name in ('eye','prt0001','flash_lens','face_part'): return COLORS['glass']
    if 'foot' in name or 'sole_' in name: return COLORS['feet']
    if 'jaw' in name or name=='soft_mouth_top': return COLORS['bill']
    if 'shell' in name: return COLORS['shell']
    if 'bearing' in name or 'shaft' in name: return COLORS['metal']
    if 'xl330' in name or 'np_f550' in name: return COLORS['dark']
    return COLORS['limb']

def native_items():
    source=json.loads((NATIVE/'neutral-geometry.json').read_text())
    parts=[]
    for i,p in enumerate(source['visual_parts']):
        T=np.array(p['matrix']); T[:3,:3]*=1000
        mesh=p['mesh']
        parts.append(dict(name=f"{i:02}_{mesh}",mesh=str((NATIVE/'assets'/(mesh+'.stl')).relative_to(ROOT)),
                          matrix=T.tolist(),color=source_color(mesh),motion=p['body']))
    return parts

def mesh_part(p):
    mesh=trimesh.load_mesh(ROOT/p['mesh'])
    mesh.apply_transform(p['matrix'])
    return mesh

def bounds(items):
    boxes=np.array([mesh_part(p).bounds for p in items])
    return np.stack([boxes[:,0].min(axis=0),boxes[:,1].max(axis=0)])

def main():
    items=native_items()
    b=bounds(items)
    print('Native bounds mm',b.tolist(),'dimensions',np.diff(b,axis=0).round(3).tolist())

if __name__=='__main__':
    main()
