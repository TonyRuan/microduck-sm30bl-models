"""Replay the delivered 1.80x hardware through the current single-support search."""
import hashlib
import importlib.util
import json
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
import sys

from scipy.spatial import ConvexHull

ROOT=Path(__file__).resolve().parents[2]
OLD=ROOT/'compact'
SOURCE=ROOT/'compact_small/tools/one_foot.py'
FILE=Path(__file__).parent/'上一版单足试算.json'
# Bind the predecessor's scene loader, gravity budget and reference frames
# before importing the identical optimization implementation.
sys.path[:0]=[str(OLD/'tools'),str(OLD/'frame')]
from gravity import model
from reference import OUT
from verify import Checker,items_for
spec=importlib.util.spec_from_file_location('support_search',SOURCE)
search=importlib.util.module_from_spec(spec)
spec.loader.exec_module(search)
assert search.OUT==OUT==OLD/'outputs'
assert search.model is model and search.items_for is items_for


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def side_result(side):
    layout=json.loads((OUT/'frame/placement.json').read_text())
    assembly=json.loads((OUT/'assembly/parts.json').read_text())
    motion=json.loads((OUT/'frame/motion-check.json').read_text())['isolated']
    checker=Checker(layout['joints'],items_for(layout['joints']))
    hulls=[it['raw'].vertices[ConvexHull(it['raw'].vertices).vertices] for it in checker.items]
    return search.run(side,layout,assembly,checker,hulls,motion)


if __name__=='__main__':
    sides=('left','right')
    with ProcessPoolExecutor(max_workers=2) as executor:
        results=dict(zip(sides,executor.map(side_result,sides)))
    source_files=[SOURCE,Path(__file__),OLD/'tools/gravity.py',OLD/'frame/verify.py',
                  OUT/'assembly/parts.json',OUT/'frame/placement.json',OUT/'frame/motion-check.json',OUT/'validation/stance.json']
    result=dict(target='1.80x MicroDuck SM30BL, delivered predecessor; neutral height 476 mm.',
        method='Calls the same compact_small/tools/one_foot.py run() implementation independently on both predecessor support sides. Three differential-evolution seeds, 12000 targeted weight-shift proposals per side, collision-filtered planted-start beam search, shared criteria for contact, ground, both rated motor torques and 1.9 mm support/swing. Uses prior meshes, mass model, neutral electronics 250 g at [-62.8,0,163.15] mm and planted start 7.5 degrees. Finite static posture search, no gait or dynamic test.',
        input_sha256={str(p.relative_to(ROOT)):sha(p) for p in source_files},sides=results)
    FILE.write_text(json.dumps(result,indent=2)+'\n')
    for s,r in results.items():
        c=r['candidate']
        print(s,c['passes'],c['floor_min_mm'],[(k,p['sole_margin_mm'],p['swing_min_z_mm'],p['max_rated_fraction']) for k,p in c['by_servo'].items()],flush=True)
