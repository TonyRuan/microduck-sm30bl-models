"""Recheck original runs, challenge, and a constructed threshold edge case in this folder."""
from audit import *
import subprocess
def json_at(path):
    return json.loads(path.read_text())
def execute(files,out_dir,*options):
    subprocess.run([sys.executable,str(HERE/'audit.py'),'--p6',str(DEFAULT),'--out-dir',str(out_dir),*options,*map(str,files)],check=True)
def main():
    records={}
    sample=HERE/'synthetic';sample.mkdir(exist_ok=True)
    q=np.zeros((12,22));q[:,2]=.4;q[:,3]=1
    for i,(j,s,on,off) in enumerate([(2,-1,54.,54.578),(12,1,54.,54.578),(5,-1,55.,56.948)]):
        q[4*i+np.arange(4),j+7]=s*np.radians([on,on+.1,off+.00001,off+.04])
    mixed=sample/'seat_mixed.npz'
    np.savez(mixed,qpos=q)
    probe=DEFAULT/'probe';files=[probe/'runs/ff.npz',DEFAULT/'failed/challenge.npz']
    if '--run' in sys.argv:
        execute([mixed,*files],HERE/'validation','--jobs','2')
        execute(files,HERE/'exact','--exact','--stride','23','--no-ground')
    for original in json_at(probe/'summary.json'):
        tag=original['tag'];d=DEFAULT/'failed' if tag=='challenge' else probe/'runs'
        old=json_at(d/(tag+'_cad.json'))
        with np.load(d/(tag+'.npz'),allow_pickle=False) as a:rows=a['qpos']
        result=classify(rows,old['hits'])
        assert result['summary_py_other']==original['other']
        assert result['contacts']==original['contacts']
        records[tag]=dict(summary_matches=True,mesh_checked=False,clashes=old['clashes'],other=result['other'])
        if tag not in ('ff','challenge'):continue
        v=json_at(HERE/'validation'/(tag+'_cad.json'))
        for name,value in old.items():assert v[name]==value,(tag,name)
        assert v['other']==v['summary_py_other']==original['other']
        assert not v['confirmed_secondary_ms'] and not v['secondary_risk_ms']
        exact=json_at(HERE/'exact'/(tag+'_cad.json'))
        expected={k:[i//23 for i in ids if i%23==0] for k,ids in old['hits'].items()}
        assert exact['hits']=={k:v for k,v in expected.items() if v}
        assert not exact['interval_cache'] and not exact['ground_checked'] and 'ground_near' not in exact
        records[tag].update(mesh_checked=True,production_fields_identical=True,exact_stride23=True,
                            ground_mm=v['min_ground_mm'],sha256=v['sha256'])
    v=json_at(HERE/'validation/seat_mixed_cad.json')
    assert v['clashes']==9 and v['summary_py_other']==9 and v['other']==6
    assert v['secondary_risk_ms']==v['other_ms']==[2,3,6,7,10,11]
    assert v['confirmed_secondary_ms']==[3,7,11]
    records['seat_mixed']=dict(synthetic=True,raw=v['clashes'],summary_py_other=9,other=6,threshold_risk=6,stock_fcl=3)
    write_json(HERE/'verification.json',records)
    print('Verified',len(records),'cases')
if __name__=='__main__':main()
