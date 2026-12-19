"""Before-and-after trunk FE using the same material, load and boundary assumptions."""
from pathlib import Path
from tempfile import TemporaryDirectory
import shutil
import json
import os
import sys
import subprocess

import numpy as np
from compare import digest,HERE,ROOT,STOCK,UPDATE,PORTS
from service import peak_response,LOADS

CASES={'ports_open':UPDATE/'trunk.stl','before_ports':UPDATE/'trunk_before_ports.stl'}
PITCH=1.4


def compute(case):
    sys.path.insert(0,str(ROOT/'compact_small/thigh'))
    from bridge_stiffness import run
    with TemporaryDirectory(dir=HERE,prefix='trunk-') as temp:
        dst=Path(temp)/'outputs/frame'
        (dst/'STL').mkdir(parents=True)
        shutil.copy2(STOCK/'placement.json',dst/'placement.json')
        shutil.copy2(CASES[case],dst/PORTS['trunk']['mesh'])
        row=run(str(Path(temp).relative_to(ROOT)),'trunk',PITCH)
    row['edition']='review_42/revisions/'+CASES[case].name
    assert row['file_sha256']==digest(CASES[case])
    (HERE/f'trunk_{case}.json').write_text(json.dumps(row,indent=2)+'\n')


def main():
    if len(sys.argv)>1:
        compute(sys.argv[1])
        return
    env={**os.environ,'VECLIB_MAXIMUM_THREADS':'1','OMP_NUM_THREADS':'1','OPENBLAS_NUM_THREADS':'1'}
    data={}
    for name,src in CASES.items():
        dest=HERE/f'trunk_{name}.json'
        if not dest.exists() or json.loads(dest.read_text())['file_sha256']!=digest(src):
            subprocess.run([sys.executable,str(Path(__file__).resolve()),name],env=env,check=True)
        data[name]=json.loads(dest.read_text())
        print(name,data[name]['cases'],flush=True)
    reference=STOCK/'STL/trunk.stl'
    old=json.loads((STOCK.parent/'validation/action_stiffness_trunk.json').read_text())['trials']
    data['original']=next(r for r in old if r['file_sha256']==digest(reference) and r['pitch_mm']==PITCH)
    loads=json.loads(LOADS.read_text())['sampled']['trunk']
    wrenches=np.asarray([r['neutral_coordinates_force_N']+r['neutral_coordinates_moment_Nmm'] for r in loads])
    results={}
    for case,row in data.items():
        K=np.array(row['common_carriage_stiffness_N_mm_rad'])
        q=np.linalg.solve(K,np.diag([10,10,20,500,500,500]))
        results[case]=dict(mesh_sha256=row['file_sha256'],volume_mm3=row['solid_volume_mm3'],
                    detached_voxels=row['detached_voxel_cells'],clamp_and_load_nodes=[row['clamped_nodes'],row['loaded_nodes']],
                    distributed_vertical_20N_mm=row['cases'][0]['force_direction_port_displacement_mm'],
                    distributed_lateral_10N_mm=row['cases'][1]['force_direction_port_displacement_mm'],
                    rigid_center_xyz_10_10_20N_mm=q.diagonal()[:3].tolist(),
                    rigid_center_rotations_each_500Nmm_deg=np.degrees(q.diagonal()[3:]).tolist(),
                    service=peak_response(K,wrenches,loads))
    print([(n,round(r['service']['peak_xyz_shift_mm']['value'],4),round(r['service']['peak_rotation_deg']['value'],4)) for n,r in results.items()])
    (HERE/'trunk_comparison.json').write_text(json.dumps(dict(method='1.4 mm midpoint voxel tetrahedra, fixed left and right hip yaw faces; moving neck pitch interface. Original 97 quasi-static loads and matched distributed force tests. Isotropic solid, E 1500 MPa, nu 0.34.',pitch_mm=PITCH,n_service=len(loads),trials=results),indent=2,ensure_ascii=False)+'\n')


if __name__=='__main__':main()
