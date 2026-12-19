from pathlib import Path
import trimesh,json
D=Path(__file__).resolve().parent
p={}
for path in (D/'cad').glob('*.stl'):
 a=trimesh.load(path);p[path.stem]=dict(xyz=a.center_mass.tolist(),g=a.volume*.00127,iy=a.moment_inertia[1,1]*1.27e-12)
(D/'properties.json').write_text(json.dumps(p,indent=2))
