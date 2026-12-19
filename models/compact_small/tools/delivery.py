"""Audit the delivered geometry/print manifests, then create a portable project zip."""
import csv
import hashlib
import json
from pathlib import Path
import re
import zipfile

import numpy as np
import trimesh

from reference import ROOT, OUT, configuration_sha256

PACKAGE=ROOT/'MicroDuck_SM30BL_缩小版.zip'
TOP='MicroDuck_SM30BL_Small'
C=ROOT/'compact_small'


def read(path):
    return json.loads(path.read_text())


def digest(path):
    with path.open('rb') as stream:
        return hashlib.file_digest(stream,'sha256').hexdigest()


def audit():
    reports=[]
    for group in ['joint','frame','thigh','skin','tray','fit']:
        folder=OUT/group/'print' if group!='fit' else OUT/'joint/fit'
        checks=read(folder/'slice_check.json')
        rows={r['name']:r for r in checks['parts']}
        assert set(rows)=={p.stem for p in folder.glob('*.stl')}
        for name,r in rows.items():
            path=folder/(name+'.stl')
            assert r['sha256']==digest(path) and r['layers']>0 and r['g1_moves_with_e']>0,path
            b=np.array(r['bounds_xy'])
            assert (b[0]>=0).all() and (b[1]<=220).all(),name
            m=trimesh.load_mesh(path)
            assert m.is_volume and np.all(m.extents<=[220.01,220.01,250.01]) and abs(m.bounds[0,2])<.02,path
            reports.append(dict(group=group,name=name,sha256=r['sha256'],layers=r['layers']))
    with (C/'整机BOM.csv').open(encoding='utf-8-sig') as f: rows=list(csv.reader(f))[1:]
    prints=[r for r in rows if r[0].endswith('打印件') and r[2].endswith('.stl') and int(r[4])>0]
    assert len(prints)==30 and sum(int(r[4]) for r in prints)==86
    assert all((C/r[2]).is_file() for r in prints)
    active=read(OUT/'validation/ports.json')
    assert active['ports']==36 and all(not r['obstructed_center_samples'] and not r['missing_annular_samples'] for r in active['records'])
    motion=read(OUT/'frame/motion-check.json')
    assert read(OUT/'frame/neutral.json')==motion['neutral_positive_volumes_mm3']=={}
    stance=read(OUT/'validation/stance.json')
    assert stance['selected_angle_deg'] is not None and all(not r['overlap'] and not r['below_floor_mm'] for r in stance['checks'] if r['degrees']<=stance['selected_angle_deg'])
    assert not any(read(OUT/'tray/fit.json')['neutral_overlap_mm3'].values())
    assert all(v['nominal_ok'] for v in read(OUT/'validation/actions.json')['actions'].values())
    assert read(OUT/'validation/preview.json')['channels']>0
    assert not read(OUT/'validation/螺钉工具通道.json')['flagged']
    for n,v in read(OUT/'frame/placement.json')['links'].items():
        mf=OUT/'frame'/v['mesh']
        actual=trimesh.load_mesh(mf)
        assert actual.is_volume and abs(actual.volume/1000-v['volume_cm3'])<.02,n
    assert (OUT/'views/双足动作.gif').is_file()
    assert read(OUT/'validation/load_variation.json')['nominal']['servos']['A2']['mass_kg']>0
    assert set(read(OUT/'validation/single_support.json')['sides'])=={'left','right'}
    assert len(read(OUT/'validation/上一版与缩小版行程.json')['axes'])==15
    asm=read(OUT/'assembly/parts.json')
    configuration=configuration_sha256(asm)
    assert all(read(OUT/'validation'/name)['configuration_sha256']==configuration for name in ('actions.json','single_support.json'))
    for p in asm:
        assert (ROOT/p['mesh']).is_file()
        if p['step']:assert (ROOT/p['step']).is_file()
    check=OUT/'validation/装配STEP回读.json'
    step=OUT/'assembly/缩小版_全装配.step'
    result=read(check) if check.is_file() else {}
    if result.get('step_sha256')!=digest(step) or result.get('configuration_sha256')!=configuration:
        result=read_step()
    result.update(production_print_types=len(prints),printed_parts_installed=sum(int(r[4]) for r in prints),
                  checked_production_and_fit_stls=len(reports),verified_print_hashes=reports)
    (OUT/'validation/delivery.json').write_text(json.dumps(result,indent=2)+'\n')


def read_step():
    asm=read(OUT/'assembly/parts.json')
    configuration=configuration_sha256(asm)
    step=OUT/'assembly/缩小版_全装配.step'
    assert len(asm)==161 and step.stat().st_size>0
    # Reimport once more for the delivery record independently of the exporter.
    import cadquery as cq
    full=cq.Assembly.load(str(step))
    by_name={c.name:c for c in full.children}
    assert len(full.children)==len(asm) and set(by_name)=={p['name'] for p in asm}
    local={}
    max_center_error=max_volume_error=0.
    for p in asm:
        entry=by_name[p['name']]
        shape=entry.obj
        assert shape is not None and len(shape.Solids())==1,p['name']
        key=p['part']
        if key not in local:
            assert shape.isValid(),p['name']
            if p['category'] in ('frame','skin'):
                m=trimesh.load_mesh(ROOT/p['mesh'])
                center=m.center_mass;volume=m.volume
            else:
                src=cq.importers.importStep(str(ROOT/p['step'])).val()
                center=src.Center().toTuple();volume=src.Volume()
            local[key]=(center,volume,shape.Center().toTuple(),shape.Volume())
        center,volume,imported_center,imported_volume=local[key]
        # Product geometry is shared by instances. Check every named placement.
        placed=entry.loc.wrapped.Transformation()
        actual=np.array([[placed.Value(i,j) for j in range(1,5)] for i in range(1,4)])
        T=np.array(p['matrix'])
        assert np.allclose(actual,T[:3],atol=.00002),p['name']
        distance=np.linalg.norm(actual@np.r_[imported_center,1]-(T@np.r_[center,1])[:3])
        fraction=abs(imported_volume-volume)/volume
        assert distance<.005 and fraction<.00005,(p['name'],distance,fraction)
        max_center_error=max(max_center_error,distance)
        max_volume_error=max(max_volume_error,fraction)
    compound=full.toCompound();bbox=compound.BoundingBox()
    count=len(compound.Solids())
    assert count==len(asm)
    xyz=[bbox.xlen,bbox.ylen,bbox.zlen]
    assert np.allclose(xyz,read(OUT/'validation/assembly.json')['size_xyz_mm'],atol=.12)
    result=dict(configuration_sha256=configuration,component_count=len(asm),step_solids_after_import=count,step_dimensions_mm=xyz,step_sha256=digest(step),
                max_center_error_mm=max_center_error,max_relative_volume_error=max_volume_error)
    (OUT/'validation/装配STEP回读.json').write_text(json.dumps(result,indent=2)+'\n')
    return result


def package():
    files=set()
    for folder in [C, ROOT/'sources']:
        for p in folder.rglob('*'):
            if p.is_file() and not any(s.startswith('.') or s=='__pycache__' for s in p.relative_to(ROOT).parts):
                files.add(p)
    for name in ['work/servo/build_reference.py','work/frame/validate.py','work/loads/static_loads.py','work/loads/single_support.py',
                 'outputs/assembly/parts.json','outputs/joint/joint_parts.json','compact/frame/verify.py',
                 'compact/frame/layout.py','compact/frame/bridges.py','compact/tools/reference.py',
                 'compact/tools/gravity.py','compact/outputs/assembly/parts.json','compact/outputs/validation/stance.json']:
        files.add(ROOT/name)
    # Inputs for the reference-to-small link refit, geometry replay and stiffness comparison.
    ref=ROOT/'compact/outputs'
    for group in ['frame','joint','skin','tray','thigh']:
        for f in (ref/group).rglob('*'):
            rel=f.relative_to(ref)
            if f.is_file() and f.suffix.lower() in ('.stl','.json') and 'print' not in rel.parts and 'fit' not in rel.parts:
                files.add(f)
    # Meshes used for the separate single-joint comparison against the earliest prototype.
    for p in read(ROOT/'outputs/assembly/parts.json'):files.add(ROOT/p['mesh'])
    for k in read(ROOT/'outputs/joint/joint_parts.json')['parts']:files.add(ROOT/'outputs/joint'/(k+'.stl'))
    for part in read(OUT/'assembly/parts.json'):
        assert ROOT/part['mesh'] in files,part
    docs=[p for p in files if p.suffix=='.md' and C in p.parents]
    for doc in docs:
        for destination in re.findall(r'\]\(([^)]+)\)',doc.read_text()):
            if destination.startswith(('http:','https:','#')):continue
            resolved=(doc.parent/destination.split('#')[0]).resolve()
            assert resolved in files or (resolved.is_dir() and any(resolved in p.parents for p in files)),(doc,destination)
    tmp=PACKAGE.with_suffix('.partial')
    with zipfile.ZipFile(tmp,'w',compression=zipfile.ZIP_DEFLATED,compresslevel=4,allowZip64=True) as z:
        z.writestr(TOP+'/先读我.md','# MicroDuck · 单边轴 SM30BL 缩小版\n\n[打开缩小版说明、预览与打印入口](compact_small/README.md) · [装配顺序](compact_small/装配顺序.md) · [整机物料表](compact_small/整机BOM.csv)\n\n正式件在 compact_small/outputs 下五个分类的 print 文件夹。compact 与顶层 outputs 仅存重建和对比所需的上一版几何。sources 保存上游模型、尺寸依据和许可。\n')
        for p in sorted(files):z.write(p,TOP+'/'+p.relative_to(ROOT).as_posix())
    with zipfile.ZipFile(tmp) as z:
        assert z.testzip() is None
        assert TOP+'/compact_small/outputs/assembly/缩小版_全装配.step' in z.namelist()
    tmp.replace(PACKAGE)
    print(PACKAGE.name,PACKAGE.stat().st_size,'bytes,',len(files)+1,'entries, CRC OK',flush=True)


if __name__=='__main__':
    import argparse
    parser=argparse.ArgumentParser()
    parser.add_argument('--step-only',action='store_true')
    if parser.parse_args().step_only:
        print(read_step(),flush=True)
    else:
        audit()
        package()
