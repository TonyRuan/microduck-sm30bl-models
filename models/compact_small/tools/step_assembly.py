"""Write an AP214 assembly with exact faceted solids and native analytic CAD parts."""
import re
from tempfile import TemporaryDirectory
from pathlib import Path

import numpy as np
import trimesh

from reference import ROOT

HEADER = """ISO-10303-21;
HEADER;
FILE_DESCRIPTION(('MicroDuck mechanical assembly'),'2;1');
FILE_NAME('MicroDuck','',('MicroDuck builder'),(''),'MicroDuck CAD','','');
FILE_SCHEMA(('AUTOMOTIVE_DESIGN { 1 0 10303 214 1 1 1 1 }'));
ENDSEC;
DATA;
"""
IDENTITY = np.eye(4)
ID_PATTERN = re.compile(r'#(\d+)')


def number(x):
    return f'{float(x):.15E}'


def triplet(vals):
    return '(' + ','.join(map(number, vals)) + ')'


def explicit_edges(path, target):
    """Sew exact STL facets when the mesh includes collinear seam vertices."""
    import cadquery as cq
    from OCP.RWStl import RWStl
    from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeShapeOnMesh

    faces=cq.Shape.cast(BRepBuilderAPI_MakeShapeOnMesh(RWStl.ReadFile_s(str(path))).Shape()).Faces()
    shell=cq.Shell.makeShell(faces)
    result=cq.Solid.makeSolid(shell)
    assert shell.Closed() and result.isValid() and result.Volume()>0,path
    cq.exporters.export(result,str(target))


class Step:
    def __init__(self, stream):
        self.stream = stream
        self.count = 0

    def reserve(self):
        self.count += 1
        return f'#{self.count}'

    def set(self, ref, data):
        self.stream.write(f'{ref}={data};\n')

    def add(self, data):
        ref = self.reserve()
        self.set(ref, data)
        return ref

    def placement(self, matrix):
        pos = self.add(f"CARTESIAN_POINT('',{triplet(matrix[:3,3])})")
        z = self.add(f"DIRECTION('',{triplet(matrix[:3,2])})")
        x = self.add(f"DIRECTION('',{triplet(matrix[:3,0])})")
        return self.add(f"AXIS2_PLACEMENT_3D('',{pos},{z},{x})")

    def init(self):
        self.stream.write(HEADER)
        app = self.add("APPLICATION_CONTEXT('core data for automotive mechanical design processes')")
        self.add(f"APPLICATION_PROTOCOL_DEFINITION('international standard','automotive_design',2000,{app})")
        self.pc = self.add(f"PRODUCT_CONTEXT('',{app},'mechanical')")
        self.dc = self.add(f"PRODUCT_DEFINITION_CONTEXT('part definition',{app},'design')")
        length = self.add("( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) )")
        angle = self.add("( NAMED_UNIT(*) PLANE_ANGLE_UNIT() SI_UNIT($,.RADIAN.) )")
        solid_angle = self.add("( NAMED_UNIT(*) SI_UNIT($,.STERADIAN.) SOLID_ANGLE_UNIT() )")
        tol = self.add(f"UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(1.E-07),{length},'distance_accuracy_value','')")
        self.ctx = self.add(f"( GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT(({tol})) GLOBAL_UNIT_ASSIGNED_CONTEXT(({length},{angle},{solid_angle})) REPRESENTATION_CONTEXT('','3D') )")
        self.origin = self.placement(IDENTITY)

    def product(self, name, representation):
        p = self.add(f"PRODUCT('{name}','{name}','',({self.pc}))")
        self.add(f"PRODUCT_RELATED_PRODUCT_CATEGORY('part',$,({p}))")
        f = self.add(f"PRODUCT_DEFINITION_FORMATION('','',{p})")
        definition = self.add(f"PRODUCT_DEFINITION('design','',{f},{self.dc})")
        shape = self.add(f"PRODUCT_DEFINITION_SHAPE('','',{definition})")
        self.add(f"SHAPE_DEFINITION_REPRESENTATION({shape},{representation})")
        return definition

    def appearance(self, solid, rgb):
        r,g,b=map(number,rgb)
        style=self.add(f"COLOUR_RGB('',{r},{g},{b})")
        for expr in ("FILL_AREA_STYLE_COLOUR('',{})","FILL_AREA_STYLE('',({}))","SURFACE_STYLE_FILL_AREA({})","SURFACE_SIDE_STYLE('',({}))","SURFACE_STYLE_USAGE(.BOTH.,{})","PRESENTATION_STYLE_ASSIGNMENT(({}))"):
            style=self.add(expr.format(style))
        item=self.add(f"STYLED_ITEM('color',({style}),{solid})")
        self.add(f"MECHANICAL_DESIGN_GEOMETRIC_PRESENTATION_REPRESENTATION('',({item}),{self.ctx})")

    def faceted(self, mesh_path, name, color):
        mesh = trimesh.load_mesh(mesh_path)
        assert mesh.is_volume, mesh_path
        # OpenCASCADE's poly-loop reader splits the shell at a zero-area
        # triangle. Explicit shared edges preserve its two neighbouring faces.
        if np.any(np.linalg.norm(mesh.face_normals,axis=1)<.5):
            with TemporaryDirectory() as tmp:
                analytic=Path(tmp)/'sewn.step'
                explicit_edges(mesh_path,analytic)
                return self.analytic(analytic,name,color)
        coords = [self.add(f"CARTESIAN_POINT('',{triplet(p)})") for p in mesh.vertices]
        # A face plane can be shared by coplanar triangles. A STEP axis supplied
        # with only its normal has a defined in-plane reference direction by default.
        planes = {}
        normals = mesh.face_normals
        faces = []
        for tri, normal in zip(mesh.faces, normals):
            verts = [coords[i] for i in tri]
            key = (*normal.round(11), round(float(normal@mesh.vertices[tri[0]]),9))
            plane = planes.get(key)
            if plane is None:
                direct = self.add(f"DIRECTION('',{triplet(normal)})")
                axis = self.add(f"AXIS2_PLACEMENT_3D('',{verts[0]},{direct},$)")
                plane = self.add(f"PLANE('',{axis})")
                planes[key] = plane
            loop = self.add("POLY_LOOP('',("+','.join(verts)+"))")
            bound = self.add(f"FACE_OUTER_BOUND('',{loop},.T.)")
            faces.append(self.add(f"FACE_SURFACE('',({bound}),{plane},.T.)"))
        packed = ',\n'.join(','.join(faces[i:i+16]) for i in range(0,len(faces),16))
        shell = self.add(f"CLOSED_SHELL('',({packed}))")
        solid = self.add(f"FACETED_BREP('{name}',{shell})")
        rep = self.add(f"FACETED_BREP_SHAPE_REPRESENTATION('',({self.origin},{solid}),{self.ctx})")
        if color is not None:self.appearance(solid,color)
        return self.product(name,rep), rep

    def analytic(self, path, name, color):
        # CadQuery emits these single-body part files with fixed top-level ids.
        # Keep all analytic edge curves and native surfaces unchanged.
        block = path.read_text().split('DATA;',1)[1].split('ENDSEC;',1)[0]
        assert re.search(r"#10\s*=\s*ADVANCED_BREP_SHAPE_REPRESENTATION\('',\(#11,#15\),",block)
        assert re.search(r"#15\s*=\s*MANIFOLD_SOLID_BREP",block)
        block = re.sub(r"#7\s*=\s*PRODUCT\(.*?,\(#8\)\);",f"#7=PRODUCT('{name}','{name}','',(#8));",block,count=1,flags=re.DOTALL)
        base=self.count
        high=max(map(int,ID_PATTERN.findall(block)))
        self.stream.write(ID_PATTERN.sub(lambda m:'#'+str(base+int(m[1])),block))
        self.count=base+high
        if color is not None:self.appearance(f'#{base+15}',color)
        return f'#{base+5}', f'#{base+10}'

    def link(self, num, name, root, root_rep, product, representation, pos):
        relation=self.add(f"NEXT_ASSEMBLY_USAGE_OCCURRENCE('{num}','{name}','',{root},{product},$)")
        definition=self.add(f"PRODUCT_DEFINITION_SHAPE('Placement','',{relation})")
        transform=self.add(f"ITEM_DEFINED_TRANSFORMATION('','',{self.origin},{pos})")
        rr=self.add(f"( REPRESENTATION_RELATIONSHIP('','',{representation},{root_rep}) REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION({transform}) SHAPE_REPRESENTATION_RELATIONSHIP() )")
        self.add(f"CONTEXT_DEPENDENT_SHAPE_REPRESENTATION({rr},{definition})")

    def close(self):
        self.stream.write('ENDSEC;\nEND-ISO-10303-21;\n')


def write_single(mesh_path, output):
    with Path(output).open('w') as stream:
        doc=Step(stream)
        doc.init()
        doc.faceted(mesh_path,Path(mesh_path).stem,None)
        doc.close()


def write_assembly(items, output, name='MicroDuck_SM30BL_Small'):
    partial=Path(output).with_suffix('.step.tmp')
    with partial.open('w') as stream:
        doc=Step(stream)
        doc.init()
        root_rep=doc.reserve()
        root=doc.product(name,root_rep)
        definitions={}
        placements=[doc.origin]
        for i,p in enumerate(items):
            key=p['part']
            if key not in definitions:
                if p.get('step') and p['category'] not in ('frame','skin'):
                    definitions[key]=doc.analytic(ROOT/p['step'],key,p['color'])
                else:
                    definitions[key]=doc.faceted(ROOT/p['mesh'],key,p['color'])
            pos=doc.placement(np.asarray(p['matrix']))
            placements.append(pos)
            doc.link(i+1,p['name'],root,root_rep,*definitions[key],pos)
        doc.set(root_rep,"SHAPE_REPRESENTATION('',("+','.join(placements)+f"),{doc.ctx})")
        doc.close()
    partial.replace(output)
