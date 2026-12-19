from pathlib import Path
import json,tempfile,shutil,os,sys
import hashlib
import numpy as np
R=Path(__file__).resolve().parents[1];ROOT=R.parent
sys.path.insert(0,str(ROOT/'compact_small/thigh'))
from bridge_stiffness import run
dest=R/'checks/stiffness';dest.mkdir(exist_ok=True)
ref=ROOT/'compact_small/outputs/frame/placement.json'
def single(name,edition,dx):
    asset=ROOT/edition/'revisions'/(name+'.stl')
    key=hashlib.sha256(asset.read_bytes()).hexdigest()
    path=dest/(name+'_'+str(dx)+'_'+edition+'.json')
    if path.exists():
        trial=json.loads(path.read_text())
        if trial['file_sha256']==key:return trial
    with tempfile.TemporaryDirectory(dir=dest) as storage:
        base=Path(storage)/'outputs/frame'
        (base/'STL').mkdir(parents=True)
        shutil.copy2(ref,base/'placement.json')
        shutil.copy2(asset,base/json.loads(ref.read_text())['links'][name]['mesh'])
        trial=run(str(Path(storage).relative_to(ROOT)),name,dx)
        trial['edition']=edition
        assert trial['file_sha256']==key
    path.write_text(json.dumps(trial,indent=2)+'\n')
    return trial
def compare(name):
    data=[]
    for dx in [1.40,1.05]:
        both=[single(name,k,dx) for k in ('review_42','fit_42')]
        ds=[]
        for t in both:
            K=np.array(t['common_carriage_stiffness_N_mm_rad'])
            ds.append(np.diag(np.linalg.inv(K))[:3]*[10.,10.,20.])
        data.append(dict(dx=dx,old_mm=ds[0].tolist(),new_mm=ds[1].tolist(),stiffness_change_percent=((ds[0]/ds[1]-1.)*100).tolist()))
        print(name,dx,'X10 Y10 Z20 N',np.round(ds,3).tolist(),'K changes %',np.round(data[-1]['stiffness_change_percent'],1).tolist(),flush=True)
    (dest/(name+'.json')).write_text(json.dumps(data,indent=2)+'\n')
for n in sys.argv[1:]:compare(n)
