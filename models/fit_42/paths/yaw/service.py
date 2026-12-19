"""Re-use the original 97 quasi-static interface wrenches on both revisions."""
import hashlib
import json
from pathlib import Path

import numpy as np


HERE=Path(__file__).resolve().parent
ROOT=HERE.parents[2]
OUT=ROOT/'compact_small/outputs'
LOADS=OUT/'validation/端口静载.json'


def peak_response(K,wrenches,series):
    U=np.linalg.solve(K,wrenches.T).T
    shift=np.linalg.norm(U[:,:3],axis=1)
    angle=np.degrees(np.linalg.norm(U[:,3:],axis=1))
    maxima={}
    for metric,data in [('peak_xyz_shift_mm',shift),('peak_rotation_deg',angle)]:
        index=int(np.argmax(data))
        record=series[index]
        maxima[metric]=dict(value=float(data[index]),index=index,action=record['action'],angles_deg=record['q_deg'],
                            local_port_response_mm_rad=U[index].tolist(),force_N_moment_Nmm=wrenches[index].tolist())
    return maxima


def main():
    sets=json.loads(LOADS.read_text())['sampled']
    results=[]
    for trial in json.loads((HERE/'comparison.json').read_text())['trials']:
        name=trial['side']
        old=json.loads((OUT/'validation'/f'bridge_stiffness_{name}.json').read_text())['trials']
        pitch=trial['pitch_mm']
        stock=next(r for r in old if r['file_sha256']==trial['reference_sha256'] and r['pitch_mm']==pitch)
        updated=json.loads((HERE/f'{name}_{pitch:g}.json').read_text())
        assert updated['file_sha256']==trial['revised_sha256']
        assert np.allclose(stock['rigid_patch_origin_neutral_xyz_mm'],updated['rigid_patch_origin_neutral_xyz_mm'])
        series=sets[name]
        wrenches=np.array([row['neutral_coordinates_force_N']+row['neutral_coordinates_moment_Nmm'] for row in series])
        scans=[peak_response(np.array(t['common_carriage_stiffness_N_mm_rad']),wrenches,series)
               for t in [stock,updated]]
        result=dict(name=name,pitch_mm=pitch,cases=len(series),before=scans[0],after=scans[1])
        for key in scans[0]:
            result[key+'_change_pct']=100*(scans[1][key]['value']/scans[0][key]['value']-1)
        print(name,pitch,[(key,round(scans[0][key]['value'],4),round(scans[1][key]['value'],4),round(result[key+'_change_pct'],1)) for key in scans[0]])
        results.append(result)
    data=dict(method='Apply identical 97 nominal interface forces and moments per side from the original quasi-static motion audit. This isolates geometry effect; these are not dynamic or revised weight tests.',
              loads_sha256=hashlib.sha256(LOADS.read_bytes()).hexdigest(),trials=results)
    (HERE/'service.json').write_text(json.dumps(data,ensure_ascii=False,indent=2)+'\n')


if __name__=='__main__':
    main()
