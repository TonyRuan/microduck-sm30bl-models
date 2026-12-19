"""Audit the delivered geometry/print manifests, then create a portable project zip."""
import csv
import hashlib
import json
from pathlib import Path
import re
import zipfile

import numpy as np
import trimesh

from reference import ROOT, OUT

PACKAGE=ROOT/'MicroDuck_SM30BL_紧凑FDM版.zip'
TOP='MicroDuck_SM30BL_FDM'
C=ROOT/'compact'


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
    assert stance['selected_angle_deg']==7.5 and all(not r['overlap'] and not r['below_floor_mm'] for r in stance['checks'] if r['degrees']<=7.5)
    assert not any(read(OUT/'tray/fit.json')['neutral_overlap_mm3'].values())
    asm=read(OUT/'assembly/parts.json')
    for p in asm:
        assert (ROOT/p['mesh']).is_file()
        if p['step']:assert (ROOT/p['step']).is_file()
    step=OUT/'assembly/紧凑版_全装配.step'
    assert len(asm)==161 and step.stat().st_size>0
    # Reimport once more for the delivery record independently of the exporter.
    import cadquery as cq
    full=cq.importers.importStep(str(step)).val()
    bbox=full.BoundingBox()
    assert len(full.Solids())==len(asm)
    xyz=[bbox.xlen,bbox.ylen,bbox.zlen]
    assert np.allclose(xyz,read(OUT/'validation/assembly.json')['size_xyz_mm'],atol=.12)
    result=dict(component_count=len(asm),step_solids_after_import=len(full.Solids()),step_dimensions_mm=xyz,step_sha256=digest(step),
                production_print_types=len(prints),printed_parts_installed=sum(int(r[4]) for r in prints),
                checked_production_and_fit_stls=len(reports),verified_print_hashes=reports)
    (OUT/'validation/delivery.json').write_text(json.dumps(result,indent=2)+'\n')


def package():
    files=set()
    for folder in [C, ROOT/'sources']:
        for p in folder.rglob('*'):
            if p.is_file() and not any(s.startswith('.') or s=='__pycache__' for s in p.relative_to(ROOT).parts):
                files.add(p)
    for name in ['work/servo/build_reference.py','work/frame/validate.py','work/loads/static_loads.py',
                 'outputs/assembly/parts.json','outputs/joint/joint_parts.json']:
        files.add(ROOT/name)
    # Only the meshes used by the historical comparison are needed here.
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
        z.writestr(TOP+'/先读我.md','# MicroDuck · 单边轴 SM30BL 紧凑版\n\n[打开紧凑版说明、预览与打印入口](compact/README.md) · [装配顺序](compact/装配顺序.md) · [整机物料表](compact/整机BOM.csv)\n\n正式件在 compact/outputs 下五个分类的 print 文件夹。顶层 outputs 仅存比较旧方案所需的参考网格。sources 保存上游模型、尺寸依据和许可。\n')
        for p in sorted(files):z.write(p,TOP+'/'+p.relative_to(ROOT).as_posix())
    with zipfile.ZipFile(tmp) as z:
        assert z.testzip() is None
        assert TOP+'/compact/outputs/assembly/紧凑版_全装配.step' in z.namelist()
    tmp.replace(PACKAGE)
    print(PACKAGE.name,PACKAGE.stat().st_size,'bytes,',len(files)+1,'entries, CRC OK',flush=True)


if __name__=='__main__':
    audit()
    package()
