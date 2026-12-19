"""Finite-element linear stiffness under a force applied at each last port."""
import json
from pathlib import Path
import sys

C = Path(__file__).resolve().parents[1]
OUT = C / 'outputs'
sys.path.insert(0, str(C / 'thigh'))
sys.path.insert(0, str(C / 'tools'))
from bridge_stiffness import run
from gravity import model
from static_loads import subtree


def evaluate(name, layout, masses):
    # The two fixed-unit carrier attachment points share the rigid head shell.
    # Its entire last subtree deliberately bounds the load on the final brace.
    child = 'head_yaw' if name=='head_pitch_yaw' else 'head_roll'
    parts, _ = subtree(masses, layout['joints'], child)
    trials = [run('compact_small', name, dx) for dx in (1.4, 1.0)]
    result = dict(subtree=child,
        fixed_pose_subtree_mass_upper_bound_kg=sum(p.mass_g for p in parts)/1000,
        reference_force_N=5.0, lateral_N=2.5,
        report='Divide the tabulated linear FE displacement by four for 5 N vertical or 2.5 N transverse. Isotropic elastic solid E=1500 MPa, nu=0.34; the first four screw lands are clamped and the last four carry uniform distributed load. Six-degree-of-freedom last-port stiffness matrices support separate service-wrench checks.',
        trials=trials)
    path = OUT / 'validation' / ('head_link_' + name + '.json')
    path.write_text(json.dumps(result,indent=2)+'\n')


if __name__=='__main__':
    layout=json.loads((OUT/'frame/placement.json').read_text())
    assembly=json.loads((OUT/'assembly/parts.json').read_text())
    for name in sys.argv[1:] or ['head_pitch_yaw','head_yaw_roll','head_carrier']:
        evaluate(name,layout,model(assembly,layout,102))
