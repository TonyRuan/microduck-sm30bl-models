"""Run after the six Cura groups. The workspace supplies CAD coordinates and the latest MJCF."""
import csv
from collections import Counter
import hashlib
import json
from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np
from scipy.spatial import cKDTree
import trimesh
import manifold3d as md

HERE=Path(__file__).resolve().parent
PACKAGE=HERE.parent
PROJECT=PACKAGE.parents[1]/'compact_small'
MODEL=PROJECT/'walking/model'
OUTPUTS=PROJECT/'outputs'

def read(path):
    return json.loads(path.read_text())

def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()

def transform_for(group,part):
    if group=='skin':
        orientation=read(OUTPUTS/'skin/print/orientations.json')
        return np.array(next(x['world_to_print'] for x in orientation if x['part']==part))
    if group in ('frame','joint'):
        filename='orientation.json' if group=='frame' else 'print_placement.json'
        return np.array(read(OUTPUTS/group/'print'/filename)[part]['local_to_print'])
    if group=='thigh':
        return trimesh.transformations.rotation_matrix((-1 if part=='left_thigh' else 1)*np.pi/2,[1,0,0])
    if group=='tray':
        return trimesh.transformations.rotation_matrix(-np.pi/2,[0,1,0])
    raise ValueError(group)

def inspect_mesh(path):
    mesh=trimesh.load_mesh(path)
    solid=md.Manifold(md.Mesh(np.asarray(mesh.vertices,dtype=np.float32,order='C'),np.asarray(mesh.faces,dtype=np.uint32,order='C')))
    n_shells=len(mesh.split(only_watertight=False))
    assert mesh.is_volume and mesh.is_watertight and n_shells==1 and solid.status()==md.Error.NoError,path
    assert np.all(mesh.extents<=[220,220,250]) and abs(mesh.bounds[0,2])<.01,path
    below=mesh.triangles[:,:,2].max(axis=1)<=mesh.bounds[0,2]+.01
    unsupported=(mesh.face_normals[:,2]<-np.cos(np.deg2rad(50.)))&(~below)
    report=dict(name=path.stem,sha256=digest(path),file=path.relative_to(PACKAGE).as_posix(),
                valid_single_shell=bool(mesh.is_volume and n_shells==1),faces=len(mesh.faces),
                dimensions_mm=mesh.extents.round(4).tolist(),volume_mm3=round(mesh.volume,3),
                bed_contact_area_mm2=round(float(mesh.area_faces[below].sum()),3),
                downward_faces_beyond_50deg_mm2=round(float(mesh.area_faces[unsupported].sum()),3))
    return mesh,report

def main():
    bom=list(csv.reader((PACKAGE/'整机BOM.csv').open(encoding='utf-8-sig')))[1:]
    counts={row[1]:int(row[4]) for row in bom if row[0].endswith('打印件')}
    assert len(counts)==30 and sum(counts.values())==86
    xml=ET.parse(MODEL/'robot.xml')
    assembly=Counter(g.get('mesh') for g in xml.findall('.//worldbody//geom') if g.get('class')=='art')
    reports=[]
    for path in sorted((PACKAGE/'STL').rglob('*.stl')):
        group=path.parent.name
        mesh,row=inspect_mesh(path)
        part=path.stem
        assert assembly[part]==counts[part],(part,assembly[part],counts[part])
        asset=xml.find(f".//asset/mesh[@name='{part}']")
        assert np.allclose(np.fromstring(asset.get('scale'),sep=' '),.001)
        source=MODEL/'assets'/asset.get('file')
        latest=PACKAGE.parent/'servo/parts/F02_moving_fork.stl'
        if part=='F02_moving_fork':
            source=latest
        revision=PACKAGE.parent/'revisions'/(part+'.stl')
        if revision.is_file(): source=revision
        ref=trimesh.load_mesh(source)
        T=transform_for(group,part)
        assert np.isclose(np.linalg.det(T[:3,:3]),1.)
        ref.apply_transform(T)
        T[:3,3]+=mesh.bounds[0]-ref.bounds[0]
        ref.apply_translation(mesh.bounds[0]-ref.bounds[0])
        delta=max(cKDTree(a.vertices).query(b.vertices)[0].max() for a,b in [(mesh,ref),(ref,mesh)])
        row.update(source_mesh_sha256=digest(source),asset_path=source.relative_to(PROJECT.parent).as_posix(),max_vertex_error_mm=float(delta),cad_to_print=T.tolist(),
                   relative_volume_error=abs(mesh.volume/ref.volume-1),installed=counts[part])
        assert delta<.002 and row['relative_volume_error']<.0003,(part,delta,row['relative_volume_error'])
        reports.append(row)
    for path in sorted((PACKAGE/'fit').glob('*.stl')):
        _,row=inspect_mesh(path)
        row['installed']=0
        reports.append(row)
    assert len(reports)==33
    (HERE/'mesh.json').write_text(json.dumps(reports,indent=2)+'\n')
    print('Matched',len(reports),'STL checks. Max error',max(r.get('max_vertex_error_mm',0) for r in reports),flush=True)
    slices={}
    for record in HERE.glob('*_slices.json'):
        for row in read(record)['parts']:slices[row['name']]=row
    masses={}
    with (PACKAGE/'打印复核.csv').open('w',encoding='utf-8-sig',newline='') as f:
        writer=csv.writer(f)
        writer.writerow(['类别','零件名','装机数','长 × 宽 × 高 mm','单件实心 g','单件切片净重估计 g','层数','生成支撑段数','与模型顶点偏差 mm','文件'])
        for row in reports:
            part=row['name']
            data=slices[part]
            assert data['sha256']==row['sha256'] and data['layers']>0 and data['g1_moves_with_e']>0
            mass=data['mass'];nominal=row['volume_mm3']*.00127
            if row['installed']:masses[part]=round(mass,4)
            writer.writerow([Path(row['file']).parent.name,part,row['installed'],' × '.join(f'{n:.2f}' for n in row['dimensions_mm']),round(nominal,3),round(mass,3),data['layers'],data['support_paths'],round(row['max_vertex_error_mm'],6) if row['installed'] else '',row['file']])
            print(part,round(mass,2),round(mass/nominal,3),row['bed_contact_area_mm2'],data['support_paths'])
    (PACKAGE/'unit_mass_g.json').write_text(json.dumps(masses,indent=2)+'\n')
    print('Estimated PETG g',sum(masses[k]*counts[k] for k in counts),'solid g',sum(r['installed']*r['volume_mm3']*.00127 for r in reports))

if __name__=='__main__':main()
