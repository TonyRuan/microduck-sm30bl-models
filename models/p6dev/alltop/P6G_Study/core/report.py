from domain import *
from keel import pin
import shutil
from scipy.spatial import cKDTree
selected=dict(zip(keys,[72,110,6,6,6,6]))
def read(p):return json.loads(p.read_text())
def sha(f):return hashlib.sha256(f.read_bytes()).hexdigest()
def hardware(k):
    if k=='rear_tray':
        for sg in [-1,1]:
            for x,z in [(-57.333333,211.555556),(-36.533333,176.088889)]:
                yield pin(5.,np.array([x,sg*40.888889,z]),np.array([0.,-sg,0.]),.01,3.45),None
    else:
        for p in ports(k):
            n=np.array(p['normal'])
            for h in p['holes']:
                yield pin(4.3,np.array(h),n,.01,3.49),pin(2.85,np.array(h),n,5.15,120)
def publish(k,tag):
    path=D/'trials'/f'{k}_{tag:02d}'
    info=read(path/'spec.json')
    checks=sorted([read(j)for j in path.glob(k+'_*.json')],key=lambda i:i['dx'])
    assert len(checks)>=2 and all(q['same_patch_sizes'] for q in checks)
    sim=tm.load(path/'cad.stl');pr=tm.load(path/'print.stl');o=solid(orig(k));b=solid(sim)
    assert sim.body_count==pr.body_count==1 and sim.is_volume and pr.is_volume
    lands=[];entries=[];err=[]
    for land,entry in hardware(k):
        lo=o^land;hi=b^land
        lands.append(abs(lo.volume()-hi.volume()))
        err.append(abs((lo-hi).volume())+abs((hi-lo).volume()))
        if entry is not None:entries.append(abs((b^entry).volume()))
    gap=float(cKDTree(pr.vertices).query(tm.transform_points(sim.vertices,info['print_transform']))[0].max())
    op=read(D/(k+'.json'))
    old=info['old'];blank=info['restored_volume'];min_ratio=min(x['min_ratio']for x in checks)
    restore_mm3=float(blank-old)
    if k in keys[:2]:
        back=float((b-o).volume());removed=float((o-b).volume())
    else:
        back=0.;removed=old-sim.volume
    print(k,'stiff',round(min_ratio,5),'back',round(back,2),'removed',round(removed,2),'max Δland',max(lands),'XOR',max(err),'entry',max(entries+[0]),'reg',gap,flush=True)
    stats=dict(method='3D HEX8 filtered SIMP, six load cases, OC, 12-norm compliance, through-column contour extraction',tag=tag,iterations=op['iterations'],variables=op['variables'],active_voxels=op['active_voxels'],optimization_dx_mm=op['dx'],density_filter_mm=op['radius'],gradient_relative_error=op['gradient_check']['relative_error'],design_fraction=op['fraction'],restored=restore_mm3>.1,
        old_window_count={'rear_tray':24,'trunk':12}.get(k,0),restored_mm3=restore_mm3,restored_in_final_mm3=back,removed_from_old_mm3=removed,stock_mm3=blank,original_mm3=old,final_mm3=float(sim.volume),net_CAD_saved_percent=100*(1-sim.volume/old),SIMP_through_profiles=len(info['windows']),density_threshold=info.get('local_levels') or info['threshold'],min_ratio=min_ratio,checks=checks,load_cases=checks[0]['cases'],max_interface_volume_diff_mm3=max(lands),max_interface_symdiff_mm3=max(err),entry_overlap_mm3=entries,print_map_error_mm=gap,print_transform=info['print_transform'],print_sha256=sha(path/'print.stl'),cad_sha256=sha(path/'cad.stl'),base_sha256=sha(S/(k+'.stl')),single_watertight=True)
    for out in ('cad','print'):
        f=D/out/(k+'.stl')
        if not f.exists()or sha(f)!=sha(path/(out+'.stl')):shutil.copyfile(path/(out+'.stl'),f)
    if k=="trunk":stats["neck_head_clearance"]=info["neck_head_clearance"]
    if k=="trunk":stats["plug_clearance"]=info["plug_clearance"]
    if k=="trunk":
        stats["horn_clearance"]=info["horn_clearance"]
        stats["coupled"]=info["coupled"]
        stats["coupled_checks"]=read(path/'coupled_check.json')
        stats["dynamic_horn_recheck"]=read(D/'final_horn.json')
        for entry in stats["coupled_checks"].values():
            assert entry['ports_xor_mm3']<.001 and entry['entry']<.001
            for side in ('left','right'):
                for part in ('cheek','fork','horn'):
                    t=entry[side][part]
                    assert not t['hits'] and t['lower_bound']>.2
    return stats
def main():
    out={k:publish(k,t) for k,t in selected.items()}
    (D/'summary.tmp').write_text(json.dumps(out,indent=2))
    variants={}
    for path in sorted((D/'trials').glob('*')):
        j=read(path/'spec.json')
        vals=[read(f)for f in path.glob(j['key']+'_*.json')]
        variants[path.name]=dict(saved_volume_pct=100*(1-j['volume']/j['old']),min_ratio=min((v['min_ratio']for v in vals),default=None),grids=len(vals),profiles=len(j['windows']),selected=selected[j['key']]==int(path.name.split('_')[-1]))
    (D/'variants.json').write_text(json.dumps(variants,indent=2))
    (D/'summary.tmp').replace(D/'summary.json')
if __name__=='__main__':main()
