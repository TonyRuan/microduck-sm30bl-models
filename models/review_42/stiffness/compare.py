"""Re-run equivalent port stiffness cases for two revised hip bridges, one mesh at a time."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
from tempfile import TemporaryDirectory

import numpy as np


HERE=Path(__file__).resolve().parent
ROOT=HERE.parents[1]
STOCK=ROOT/'compact_small/outputs/frame'
UPDATE=HERE.parent/'revisions'
PORTS=json.loads((STOCK/'placement.json').read_text())['links']
BRIDGES=('left_yaw_roll','right_yaw_roll')


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def compute(name, dx):
    sys.path.insert(0,str(ROOT/'compact_small/thigh'))
    from bridge_stiffness import run
    with TemporaryDirectory(prefix='mesh-',dir=HERE) as temp:
        frame=Path(temp)/'outputs/frame'
        (frame/'STL').mkdir(parents=True)
        shutil.copy2(STOCK/'placement.json',frame/'placement.json')
        src=UPDATE/(name+'.stl')
        shutil.copy2(src,frame/PORTS[name]['mesh'])
        trial=run(str(Path(temp).relative_to(ROOT)),name,dx)
    trial['edition']='review_42/revisions'
    assert trial['file_sha256']==digest(src)
    (HERE/f'{name}_{dx:g}.json').write_text(json.dumps(trial,indent=2)+'\n')


def pair(name,dx):
    old=STOCK/PORTS[name]['mesh']
    data=json.loads((STOCK.parent/'validation'/f'bridge_stiffness_{name}.json').read_text())
    reference=next(t for t in data['trials'] if t['edition']=='compact_small' and t['file_sha256']==digest(old)
                   and abs(t['pitch_mm']-dx)<1e-9)
    trial=json.loads((HERE/f'{name}_{dx:g}.json').read_text())
    assert trial['file_sha256']==digest(UPDATE/(name+'.stl'))
    summary=dict(side=name,pitch_mm=dx,reference_sha256=digest(old),revised_sha256=trial['file_sha256'],
                 solid_volume_removed_pct=100*(1-trial['solid_volume_mm3']/reference['solid_volume_mm3']),
                 detached_voxel_cells=[reference['detached_voxel_cells'],trial['detached_voxel_cells']],
                 pad_nodes_before_after=[[r['clamped_nodes'],r['loaded_nodes']] for r in (reference,trial)],
                 loads=[])
    for b,a in zip(reference['cases'],trial['cases']):
        key='force_direction_port_displacement_mm'
        assert b['case']==a['case']
        summary['loads'].append(dict(case=b['case'],force_N=b['force_xyz_N'],before_mm=b[key],after_mm=a[key],
            before_peak_mm=b['peak_displacement_mm'],after_peak_mm=a['peak_displacement_mm'],
            displacement_change_pct=100*(a[key]/b[key]-1),directional_stiffness_change_pct=100*(b[key]/a[key]-1)))
    Kb,Ka=(np.asarray(r['common_carriage_stiffness_N_mm_rad']) for r in (reference,trial))
    axes=[]
    for i,label in enumerate(('X_force_10N','Y_force_10N','Z_force_20N','X_moment_0.5Nm','Y_moment_0.5Nm','Z_moment_0.5Nm')):
        load=np.zeros(6);load[i]=[10,10,20,500,500,500][i]
        old_q,new_q=[np.linalg.solve(k,load) for k in (Kb,Ka)]
        axes.append(dict(case=label,compliance_change_pct=100*(new_q[i]/old_q[i]-1),
                         old_translation_mm=old_q[:3].tolist(),new_translation_mm=new_q[:3].tolist(),
                         old_rotation_deg=np.degrees(old_q[3:]).tolist(),new_rotation_deg=np.degrees(new_q[3:]).tolist()))
    summary['rigid_port_axes']=axes
    # Invariant across compatible moment/force unit transforms.
    from scipy.linalg import eigvalsh
    summary['rigid_port_stiffness_ratios']=eigvalsh((Ka+Ka.T)*.5,(Kb+Kb.T)*.5).tolist()
    return summary


def main():
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--compute',choices=BRIDGES)
    cli.add_argument('--step',type=float)
    args=cli.parse_args()
    if args.compute:
        compute(args.compute,args.step)
        return
    results=[]
    env={**os.environ,'VECLIB_MAXIMUM_THREADS':'1','OPENBLAS_NUM_THREADS':'1','OMP_NUM_THREADS':'1'}
    for dx in [1.40,1.05]:
        for name in BRIDGES:
            dest=HERE/f'{name}_{dx:g}.json'
            if not dest.exists() or json.loads(dest.read_text())['file_sha256']!=digest(UPDATE/(name+'.stl')):
                subprocess.run([sys.executable,str(Path(__file__).resolve()),'--compute',name,'--step',str(dx)],env=env,check=True)
            row=pair(name,dx)
            results.append(row)
            print(name,dx,[(t['case'],t['before_mm'],t['after_mm'],round(t['directional_stiffness_change_pct'],2)) for t in row['loads']],
                  'worst generalized K ratio',round(min(row['rigid_port_stiffness_ratios']),3),'islands',row['detached_voxel_cells'],flush=True)
            report=dict(analysis_sha256=digest(ROOT/'compact_small/thigh/bridge_stiffness.py'),
                        geometry_inventory_sha256=digest(STOCK/'placement.json'),
                        method='Matching phase solid voxels and tetrahedral linear elasticity. Isotropic E=1500 MPa nu=.34. Hip yaw port fully held; load on hip roll port. Reference trials selected by matching SHA256 and voxel resolution. Component-level comparison only.',trials=results)
            (HERE/'comparison.json').write_text(json.dumps(report,indent=2)+'\n')


if __name__=='__main__':
    main()
