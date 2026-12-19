"""Build native-scale STEP and glTF scene of the neutral mechanism from its parts."""
import json
from pathlib import Path
import sys
import cadquery as cq
import numpy as np
import trimesh
from OCP.gp import gp_Trsf
from OCP.RWStl import RWStl
from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeShapeOnMesh

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT/'work/frame'))
import build as frame_builder

OUT = ROOT/'outputs'
DEST = OUT/'assembly'
IDENTITY = np.eye(4)
SKIN_COLORS={'torso':[.51,.72,.71],'head':[.94,.90,.79],'beak':[.97,.55,.12],
             'left_foot':[.89,.59,.22],'right_foot':[.89,.59,.22]}


def locate(matrix):
    tf = gp_Trsf()
    tf.SetValues(*matrix[:3,:].flatten())
    return cq.Location(tf)


def skin_solid(path):
    facets=cq.Shape.cast(BRepBuilderAPI_MakeShapeOnMesh(RWStl.ReadFile_s(str(path))).Shape())
    shell=cq.Shell.makeShell(facets.Faces())
    assert shell.Closed(),path
    solid=cq.Solid.makeSolid(shell)
    assert solid.isValid() and solid.Volume()>0,path
    return solid


def main():
    DEST.mkdir(parents=True,exist_ok=True)
    layout=json.loads((OUT/'frame/placement.json').read_text())
    spec=json.loads((OUT/'joint/joint_parts.json').read_text())['parts']
    scene=trimesh.Scene(base_frame='world_y_up_meters')
    step=cq.Assembly(name='Microduck_SM30BL')
    frame=frame_builder.build_frame(frame_builder.joints())
    solids={}
    manifest=[]
    visuals={}
    def place(group,name,key,path,colour,xf):
        material=cq.Color(*colour)
        group.add(solids[key],name=name,loc=locate(xf) if group is step else cq.Location(),color=material)
        manifest.append(dict(name=name if group is step else group.name+'__'+name,
                             mesh=str(path.relative_to(ROOT)),matrix=xf.tolist(),color=colour))
        if key not in visuals:
            mesh=trimesh.load_mesh(path)
            mesh.visual=trimesh.visual.ColorVisuals(mesh,face_colors=np.rint(np.array([*colour,1])*255).astype('uint8'))
            visuals[key]=mesh
            scene.geometry[key]=mesh
        # Native CAD geometry in millimetres, GLB in SI metres with Y up.
        world_to_glb=np.array([[.001,0,0,0],[0,0,.001,0],[0,-.001,0,0],[0,0,0,1]])
        scene.graph.update(frame_from=scene.graph.base_frame,frame_to=manifest[-1]['name'],
                           matrix=world_to_glb@xf,geometry=key)
    for key in spec:
        solids[key]=cq.importers.importStep(str(OUT/'joint'/(key+'.step'))).val()
    for jname, j in layout['joints'].items():
        module=cq.Assembly(name=jname)
        xf=np.array(j['matrix'])
        for key,p in spec.items():
            place(module,key,key,OUT/'joint'/(key+'.stl'),p['color'],xf)
        step.add(module,loc=locate(xf),name=jname)
    for name,p in layout['links'].items():
        solids[name]=frame[name][0]
        place(step,name,name,OUT/'frame'/p['mesh'],[.64,.72,.72],IDENTITY)
    for name,colour in SKIN_COLORS.items():
        path=OUT/'skin'/(name+'.stl')
        solids[name]=skin_solid(path)
        place(step,name,name,path,colour,IDENTITY)
    (DEST/'parts.json').write_text(json.dumps(manifest,indent=2)+'\n')
    scene.export(DEST/'Microduck_SM30BL.glb')
    step.export(str(DEST/'Microduck_SM30BL.step'))
    print('Components',len(manifest),'unique meshes',len(visuals),flush=True)
    test=cq.importers.importStep(str(DEST/'Microduck_SM30BL.step')).val()
    assert len(test.Solids())==len(manifest),(len(test.Solids()),len(manifest))
    # Compare measured physical extents with reconstructed STL scene.
    w=[]
    for p in manifest:
        m=trimesh.load_mesh(ROOT/p['mesh'])
        w.append(trimesh.transform_points(m.vertices,p['matrix']))
    w=np.vstack(w)
    bb=test.BoundingBox()
    assert np.allclose(w.max(axis=0)-w.min(axis=0),[bb.xlen,bb.ylen,bb.zlen],atol=.15)
    glb=trimesh.load_scene(DEST/'Microduck_SM30BL.glb')
    assert len(glb.graph.nodes_geometry)==len(manifest)
    report={'solid_count_step_roundtrip':len(test.Solids()),'glb_nodes':len(glb.graph.nodes_geometry),
            'bounding_box_mm':np.round(np.stack([w.min(axis=0),w.max(axis=0)]),3).tolist(),
            'dimensions_XYZ_mm':np.round(w.max(axis=0)-w.min(axis=0),3).tolist()}
    print(report)
    (OUT/'validation/assembly_test.json').write_text(json.dumps(report,indent=2)+'\n')


if __name__=='__main__':
    main()
