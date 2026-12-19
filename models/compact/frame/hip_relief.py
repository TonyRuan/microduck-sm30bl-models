"""Add explicit running clearance for the fork lip beside each roll saddle."""
from bridges import *
from verify import mesh_solids,motion_maps
def main():
    st=read(OUT/'placement.json');j=st['joints']
    log={}
    for side in ('left','right'):
        k=side+'_hip_roll';name=side+'_yaw_roll';d=st['links'][name]
        s=mesh_solids(trimesh.load_mesh(OUT/d['mesh']))
        moving=mesh_solids(trimesh.load_mesh(ROOT/'compact/outputs/joint/parts/F02_moving_fork.stl')).transform(j[k]['matrix'][:3])
        cap=s.volume()
        cuts=[]
        for deg in range(-12,13):
            t=motion_maps(j,{k:deg})[k];sc=moving.transform(t[:3])
            if sc.min_gap(s,.51)<.5:
                for shift in ([.46,0,0],[-.46,0,0],[0,.46,0],[0,-.46,0],[0,0,.46],[0,0,-.46],[0,0,0]):
                    cuts.append(sc.translate(shift))
        if cuts:
            cropped=s-md.Manifold.batch_boolean(cuts,md.OpType.Add)
            s=max(cropped.decompose(),key=lambda x:x.volume())
        m=mesh(s);assert m.is_volume and len(m.split())==1
        m.export(OUT/d['mesh']);d['volume_cm3']=round(m.volume/1000,4)
        log[k]=round(cap-m.volume,3)
    dump(OUT/'placement.json',st);dump(OUT/'roll_clearance.json',log)
if __name__=='__main__':main()
