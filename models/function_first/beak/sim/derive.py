"""Update the standalone inertial data using the CAD Python environment."""
from pathlib import Path
import json,numpy as np,hashlib,trimesh as tm
D=Path(__file__).resolve().parent
B=D.parent;A=B.parents[1]/'agile_hardware'
read=lambda p:json.loads(p.read_text())
base={i['name']:i for i in read(A/'model/full.json')}
mass=read(B/'mass.json')
parts=[];sha={}
def emit(name,g,pos,U):
    parts.append(dict(name=name,mass_g=g,com_cad_mm=list(pos),unit_inertia_m2=np.array(U).tolist()))
for key in ['guard','head_R','spacers','bolts']:
    path=B/'cad'/(key+'.stl')
    sha[key]=hashlib.sha256(path.read_bytes()).hexdigest()
    m=tm.load_mesh(path)
    assert m.is_volume
    if key!='bolts':
        emit(key,mass['sleeves' if key=='spacers' else key],m.center_mass,m.moment_inertia/m.volume*1.e-6)
stock=base['head_R']
emit('remove_head_R',-stock['mass_g'],stock['com_cad_mm'],stock['unit_inertia_m2'])
# Baseline fixed screws were included in a lumped fastener mass. Remove the
# four original M3 x 8 shares at that exact centroid and with its unit inertia.
fixed=base['head_roll__fasteners_fixed']
rod_per_mm=np.pi*1.5**2*.79*.00785
button=np.pi*2.85**2*1.65*.61*.00785
emit('remove_4x8',-4*(8*rod_per_mm+button),fixed['com_cad_mm'],fixed['unit_inertia_m2'])
for i,x in enumerate([-25.0772524,-13.0772524]):
 for j,y in enumerate([-16.18,-4.18]):
    for k,r,L,z,g in [('shaft',1.5,35.,311.216752+17.5,rod_per_mm*35.),('head',2.85,1.65,311.216752-.825,button)]:
        I=(3*r*r+L*L)/12
        emit('bolt_%s_%s%s'%(k,i,j),g,[x,y,z],np.diag([I,I,r*r/2])*1e-6)
delta=sum(t['mass_g'] for t in parts)
assert abs(delta-mass['delta'])<1e-8
(D/'properties.json').write_text(json.dumps(dict(delta_g=delta,sha256=sha,parts=parts),indent=2)+'\n')
