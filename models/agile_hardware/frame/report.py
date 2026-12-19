from core import *
from hashlib import sha256
from scipy.ndimage import label
def sha(path):
    return sha256(path.read_bytes()).hexdigest()
def info(k):
    old=read(ROOT/'weight_review/slice/stats'/f'grid35_{k}.json')
    cur=read(D/'checks'/f'{k}.json')
    geo=read(D/'checks'/f'{k}_geometry.json')
    assert cur['settings']==old['settings']
    assert old['sha256']==sha(FIT/'print/STL/frame'/f'{k}.stl')
    assert cur['sha256']==sha(D/'print'/f'{k}.stl')==geo['print_sha256']
    assert sha(REV/f'{k}.stl')==geo['source_sha256']
    assert sha(D/'cad'/f'{k}.stl')==geo['cad_sha256']
    res=dict(mass_g=cur['mass'],old_mass_g=old['mass'],saved_g=old['mass']-cur['mass'],mass_pct_saved=100*(1-cur['mass']/old['mass']))
    assert res['saved_g']>0
    mats=[stock(k),tm.load_mesh(D/'cad'/f'{k}.stl')]
    res.update(surface_area_mm2=[m.area for m in mats],enclosed_volume_mm3=[m.volume for m in mats],solid_centroid_mm=[m.center_mass.tolist() for m in mats])
    res['support_g']=[sum(v for t,v in row['lengths'].items() if t.startswith('SUPPORT'))*1.27*np.pi*(1.75/2)**2/1000 for row in [old,cur]]
    res['FEA']={}
    for dx in (1.8,1.4):
        f=D/'checks'/f'{k}_compare_{dx}.json'
        data=read(f)
        assert geo['cad_sha256']==data['candidate']['sha256']
        assert geo['source_sha256']==data['stock']['sha256']
        assert data['candidate']['ports']==data['stock']['ports']
        res['FEA'][dx]=dict(min_stiffness_ratio_orthogonal_axes=min(data['retained_stiffness_axis']),min_stiffness_ratio_any_combination=min(data['retained_stiffness_all']),vertical_mm_10N=[abs(data[k]['deflection_10N_vertical'][2]) for k in ('stock','candidate')],omitted_cells_pct=[100*data[k]['omitted']/(data[k]['cells']+data[k]['omitted']) for k in ('stock','candidate')])
    return res
if __name__=='__main__':
    report={k:info(k) for k in keys[1:]}
    print(json.dumps(report,indent=2))
    save(D/'report.json',report)
    save(D/'mass.json',{k:row['mass_g'] for k,row in report.items()})
