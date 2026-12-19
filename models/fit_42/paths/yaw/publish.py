"""Check round-trip world -> printer STL and stage only the two hip bridges."""
from common import *
from shutil import copy2
def verify(path):
    m=trimesh.load_mesh(path)
    assert m.is_volume and solid(m).status()==md.Error.NoError and len(m.split(only_watertight=False))==1,path
    return m
def run(commit):
    staging=D/'print';staging.mkdir(exist_ok=True)
    records=[]
    for key in ('left_yaw_roll','right_yaw_roll'):
        f=key+'.stl';mesh=verify(D/f);source=verify(STOCK/f)
        T=transform_for('frame',key);mesh.apply_transform(T)
        T[:3,3]-=mesh.bounds[0];mesh.apply_translation(-mesh.bounds[0])
        mesh.export(staging/f);printed=verify(staging/f)
        assert abs(printed.volume-mesh.volume)<.1
        records.append(dict(name=key,entry=read(D/'solution.json')['17' if key.startswith('left') else '26'],source_sha256=hashfile(STOCK/f),
                     source_mm3=source.volume,final_mm3=mesh.volume,removed_pct=100*(1-mesh.volume/source.volume),cad_sha256=hashfile(D/f),
                     print_sha256=hashfile(staging/f),transform_world_print=T.tolist()))
        print(key,records[-1]['removed_pct'],mesh.is_volume,printed.is_volume,flush=True)
    out('geometry.json',records)
    if commit:
        for row in records:
            f=row['name']+'.stl';copy2(D/f,REV/f);copy2(staging/f,REV/'print'/f)
if __name__=='__main__':run('--commit' in sys.argv)
