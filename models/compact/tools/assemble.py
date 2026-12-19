"""Assemble the compact parts in their mechanical zero pose; millimetres in CAD."""
import argparse
from functools import lru_cache
import json
import math
from pathlib import Path
import sys

import numpy as np
import trimesh

from reference import ROOT, OUT, ID, bounds

# Filament colours for the assembled robot. The single-joint drawing keeps
# high-contrast part colours so the interfaces can be identified during assembly.
FINISH={
    'F01_fixed_saddle': [.24,.30,.31], 'F02_moving_fork': [.33,.44,.44],
    'F03_drive_cheek': [.36,.47,.47], 'F04_bearing_cover': [.44,.53,.52],
    'head_L': [.86,.84,.78], 'head_R': [.86,.84,.78],
    'body_L': [.86,.84,.78], 'body_R': [.86,.84,.78],
    'eye_ring': [.24,.36,.38], 'face': [.18,.29,.32],
    'left_thigh': [.37,.52,.51], 'right_thigh': [.37,.52,.51],
}

def load(path):
    return json.loads(path.read_text())

def components(preview=False):
    layout=load(OUT/'frame/placement.json')
    parts=load(OUT/'joint/joint_parts.json')['parts']
    records=[]
    def add(name,kind,mesh,step,color,motion,T,material,part):
        records.append(dict(name=name,category=kind,part=part,mesh=str(mesh.relative_to(ROOT)),
                           step=str(step.relative_to(ROOT)) if step and step.exists() else None,
                           color=FINISH.get(part,color),motion=motion,matrix=np.asarray(T).tolist(),material=material))
    for name,j in layout['joints'].items():
        for key,p in parts.items():
            mesh=OUT/'joint'/p['mesh']
            add(name+'__'+key,'joint',mesh,mesh.with_suffix('.step'),p['color'],
                j[p['group']+'_motion'],j['matrix'],p['material'],key)
    if preview and 'links' not in layout:
        links={p.stem:{'mesh':'STL/'+p.name,'motion':None} for p in (OUT/'frame/STL').glob('*.stl')}
    else:
        links=layout['links']
    for key,link in links.items():
        if key in ('left_thigh','right_thigh'):continue
        add(key,'frame',OUT/'frame'/link['mesh'],OUT/'frame/STEP'/(key+'.step'),[.33,.48,.49],
            link['motion'],ID,'PETG',key)
    for p in load(OUT/'thigh/parts.json'):
        add(p['name'],'thigh',ROOT/p['mesh'],ROOT/p['step'],[.36,.56,.56],p['motion'],ID,p['material'],p['name'])
    if (OUT/'tray/tray.json').exists():
        add('rear_tray','tray',OUT/'tray/rear_tray.stl',OUT/'tray/rear_tray.step',[.33,.40,.39],None,ID,'PETG','rear_tray')
    for p in load(OUT/'skin/parts.json'):
        add(p['part'],'skin',OUT/'skin'/p['mesh'],None,p['color'],p['motion'],ID,'PETG',p['part'])
    return records

def glb(items,path):
    scene=trimesh.Scene(base_frame='world_y_up_meters')
    world_to_glb=np.array([[.001,0,0,0],[0,0,.001,0],[0,-.001,0,0],[0,0,0,1]])
    for p in items:
        key=p['part']
        if key not in scene.geometry:
            m=trimesh.load_mesh(ROOT/p['mesh'])
            m.visual=trimesh.visual.ColorVisuals(m,face_colors=np.rint(np.array([*p['color'],1])*255).astype('uint8'))
            scene.geometry[key]=m
        scene.graph.update(frame_from=scene.graph.base_frame,frame_to=p['name'],
            matrix=world_to_glb@np.array(p['matrix']),geometry=key)
    scene.export(path)
    verify=trimesh.load_scene(path)
    assert len(verify.graph.nodes_geometry)==len(items)
    assert np.allclose(verify.extents*1000,np.diff(bounds(items),axis=0)[0][[0,2,1]],atol=.01)

def step_export(items,path):
    import cadquery as cq
    from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeShapeOnMesh
    from OCP.RWStl import RWStl
    from OCP.gp import gp_Trsf
    arc=cq.Assembly(name='MicroDuck_SM30BL_Compact')
    @lru_cache(None)
    def shape(step_name, mesh_name):
        if step_name: return cq.importers.importStep(str(ROOT/step_name)).val()
        facets=cq.Shape.cast(BRepBuilderAPI_MakeShapeOnMesh(RWStl.ReadFile_s(str(ROOT/mesh_name))).Shape())
        shell=cq.Shell.makeShell(facets.Faces())
        assert shell.Closed(),mesh_name
        result=cq.Solid.makeSolid(shell)
        assert result.isValid() and result.Volume()>0,mesh_name
        return result
    for p in items:
        T=gp_Trsf();T.SetValues(*np.array(p['matrix'])[:3].ravel())
        s=shape(p['step'],p['mesh'])
        arc.add(s,name=p['name'],loc=cq.Location(T),color=cq.Color(*p['color']))
    arc.export(str(path))
    imported=cq.importers.importStep(str(path)).val()
    assert len(imported.Solids())==len(items),(len(imported.Solids()),len(items))
    b=imported.BoundingBox()
    assert np.allclose([b.xlen,b.ylen,b.zlen],np.diff(bounds(items),axis=0)[0],atol=.12)
    return len(items)

def main():
    args=argparse.ArgumentParser()
    args.add_argument('--preview',action='store_true')
    args.add_argument('--step',choices=['structure','full'])
    a=args.parse_args()
    items=components(a.preview)
    dest=OUT/'assembly'
    if a.preview:
        Path('/tmp/md2-compact-draft.json').write_text(json.dumps(dict(items=items,bounds_mm=bounds(items).tolist())))
        return
    if a.step:
        chosen=[p for p in items if p['category']!='skin'] if a.step=='structure' else items
        filename='紧凑版_承力骨架.step' if a.step=='structure' else '紧凑版_全装配.step'
        count=step_export(chosen,dest/filename)
        print('STEP read-back',filename,count,flush=True)
    else:
        (dest/'parts.json').write_text(json.dumps(items,indent=2)+'\n')
        glb(items,dest/'MicroDuck_SM30BL_Compact.glb')
        b=bounds(items)
        (OUT/'validation/assembly.json').write_text(json.dumps(dict(component_count=len(items),glb_roundtrip=True,bounds_mm=b.tolist(),size_xyz_mm=(b[1]-b[0]).round(3).tolist()),indent=2)+'\n')

if __name__=='__main__':
    main()
