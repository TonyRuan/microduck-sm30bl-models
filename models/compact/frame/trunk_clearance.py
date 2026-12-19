"""Route the three-way body bridge with hip sweeps as additional keep-outs."""
import numpy as np
from bridges import *
from verify import motion_maps
def main():
    st=read(OUT/'placement.json');j=st['joints'];specs=link_specs(j)
    parts={n:trimesh.load_mesh(OUT/v['mesh']) for n,v in st['links'].items() if n!='trunk'}
    obstacles=list(parts.values())
    otherports=[q for n,s in specs.items() if n!='trunk' for q in s['ports']]
    for q in st['skin_ports'].values():otherports.append(pp(j,q['joint'],q['local_port']))
    tray=ROOT/'compact/outputs/tray/rear_tray.stl'
    if tray.exists():obstacles.append(trimesh.load_mesh(tray))
    obstacles += [trimesh.load_mesh(ROOT/'compact/outputs/skin'/(s+'.stl')) for s in ['body_L','body_R']]
    for side in ('left','right'):
        name=side+'_yaw_roll';motor=side+'_hip_yaw'
        for d in (-12,-6,6,12):
            tr=motion_maps(j,{motor:d})[motor]
            m=parts[name].copy();m.apply_transform(tr);obstacles.append(m)
            m=trimesh.load_mesh(ROOT/'compact/outputs/joint/moving.stl')
            m.apply_transform(tr@np.array(j[motor]['matrix']));obstacles.append(m)
    field=clearance(actual_cells(j),otherports,obstacles);sp=specs['trunk'];ppp=sp['ports']
    solids=[pbox(p) for p in ppp];paths=[]
    for p in ppp:
        a=p['center']+11.*p['normal'];pr=astar(field,a,vec(sp['hub']),rad=5.5)
        pr=[p['center']+THICK/2*p['normal']]+pr
        solids.append(link_ribbon(pr));paths.append([p.round(3).tolist() for p in pr])
    m=mesh(finish(md.Manifold.batch_boolean(solids,md.OpType.Add),ppp))
    assert m.is_volume and len(m.split())==1
    data=st['links']['trunk'];m.export(OUT/data['mesh']);data['volume_cm3']=round(m.volume/1000,4)
    st['routes']['trunk']=paths;dump(OUT/'placement.json',st)
    print('trunk',m.volume/1000)
if __name__=='__main__':main()
