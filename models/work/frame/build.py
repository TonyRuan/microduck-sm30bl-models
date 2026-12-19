"""CadQuery frame generator. All coordinates in neutral robot world millimetres."""
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import cadquery as cq
import numpy as np
import trimesh

ROOT = Path(__file__).resolve().parents[2]
DEST = ROOT / "outputs/frame"
SRC = ROOT / "sources/microduck"
V = cq.Vector
UP = np.array([0., 0., 1.])
FRONT = np.array([1., 0., 0.])
RADIUS = 7.
PILOT_DIA = 4.0
PILOT_DEPTH = 5.2
PAD_SIZE = 23
PAD_DEPTH = 8


def as_vec(a):
    return V(*[float(v) for v in a])


def cylinder(a, b, radius):
    a, b = np.array(a), np.array(b)
    d = b - a
    return cq.Solid.makeCylinder(radius, float(np.linalg.norm(d)), as_vec(a), as_vec(d))


def box(a, b):
    lo, hi = np.minimum(a, b), np.maximum(a, b)
    return cq.Solid.makeBox(*(hi - lo), as_vec(lo))


def rounded_path(points, radius=RADIUS):
    points = [np.array(p, dtype=float) for p in points]
    pieces = [cylinder(a, b, radius) for a, b in zip(points, points[1:]) if np.any(a != b)]
    pieces.extend(cq.Solid.makeSphere(radius, as_vec(p), angleDegrees1=-90) for p in points[1:-1])
    return pieces


def transform_axes(joint_axis, out_direction, center):
    z, y = np.array(joint_axis), np.array(out_direction)
    x = np.cross(y, z)
    matrix = np.eye(4)
    matrix[:3, :3] = np.column_stack([x,y,z])
    matrix[:3, 3] = np.array(center) - 20*z
    assert abs(np.linalg.det(matrix)-1)<1e-8
    return matrix


def joints():
    official = {j['joint']:j for j in json.loads((SRC/'neutral-geometry.json').read_text())['joints']}
    # Check the joint tree against the named public assembly at build time.
    src = ET.parse(SRC/'robot_allcollisions.xml')
    xml_names = {j.attrib['name'] for j in src.findall('.//worldbody//body/joint') if j.get('name')}
    out = {}
    def add(name, parent, point, direction):
        rec = official[name]
        assert name in xml_names
        mat = transform_axes(rec['axis'], direction, point)
        out[name] = dict(parent=parent, center=point, axis=rec['axis'], matrix=mat.tolist(),
                         original_range_deg=rec['range_deg'], original_center_mm=rec['position'])
    for side,s in [('left',1),('right',-1)]:
        add(f'{side}_hip_yaw', None, [-86,s*60,310], FRONT)
        add(f'{side}_hip_roll', f'{side}_hip_yaw', [0,s*60,306], -UP)
        add(f'{side}_hip_pitch', f'{side}_hip_roll', [0,s*60,218], -UP)
        add(f'{side}_knee', f'{side}_hip_pitch', [0,s*60,132], -UP)
        add(f'{side}_ankle', f'{side}_knee', [0,s*60,46], -UP)
    add('neck_pitch', None, [37,0,398], UP)
    add('head_pitch','neck_pitch', [37,0,484], UP)
    add('head_yaw','head_pitch', [89,0,486], [0,1,0])
    add('head_roll','head_yaw', [99,0,575], UP)
    add('mouth','head_roll', [124,0,639], FRONT)
    return out


def port(joints, name, moving):
    j = joints[name]
    m, c = np.array(j['matrix']), np.array(j['center'])
    y = m[:3,1]
    n = y if moving else -y
    center = c + n*(29 if moving else 43)
    return center, n, m[:3,0], m[:3,2]


def make_pad(p):
    c,n,u,v = p
    # XY / YZ / ZX port normals keep the block faces exactly on the common datums.
    a, b = c - PAD_SIZE/2*(u+v), c + PAD_SIZE/2*(u+v) + PAD_DEPTH*n
    return box(a,b)


def pilot_holes(p):
    c,n,u,v = p
    return [cylinder(c+n*(-.1)+f, c+n*PILOT_DEPTH+f, PILOT_DIA/2)
            for sx in [-6,6] for sz in [-6,6] for f in [sx*u+sz*v]]


def build_frame(j):
    frame = {}
    def make(name, motion, ports, beams, extra=(), holes=()):
        stock = [make_pad(p) for p in ports] + list(beams) + list(extra)
        solid = stock[0].fuse(*stock[1:]).clean()
        cutters = [h for p in ports for h in pilot_holes(p)] + list(holes)
        solid = solid.cut(*cutters).clean()
        if len(solid.Solids()) != 1 or not solid.isValid():
            raise ValueError(f"{name} failed B-rep single-solid check")
        frame[name] = solid.Solids()[0],motion
    def connecting(name, a, b, path, radius=RADIUS):
        p,q = port(j,a,True),port(j,b,False)
        # Start/end 3 mm inside the corresponding end blocks.
        first, last = p[0]+5*p[1],q[0]+5*q[1]
        make(name, a, [p,q], rounded_path([first,*path,last],radius))
    for side,s in [('left',1),('right',-1)]:
        yy = s*60
        connecting(f'{side}_yaw_to_roll',f'{side}_hip_yaw',f'{side}_hip_roll',
                   [(-44,yy,310),(-44,yy,347),(-34,yy,358),(0,yy,358)])
        for parent,child,slug in [('hip_roll','hip_pitch','hip'),('hip_pitch','knee','thigh'),('knee','ankle','shin')]:
            a,b = f'{side}_{parent}', f'{side}_{child}'
            p,q = port(j,a,True),port(j,b,False)
            # All four holes are symmetric; these short opposite faces use a full web.
            c0,c1 = p[0],q[0]
            make(f'{side}_{slug}_spacer',a,[p,q],[],[box(np.minimum(c0,c1)-[11.5,11.5,0], np.maximum(c0,c1)+[11.5,11.5,0])])
    p,q = port(j,'neck_pitch',True),port(j,'head_pitch',False)
    make('neck_spacer','neck_pitch',[p,q],[],[box(np.minimum(p[0],q[0])-[11.5,11.5,0],np.maximum(p[0],q[0])+[11.5,11.5,0])])
    connecting('pitch_to_head_yaw','head_pitch','head_yaw',[(37,0,524),(37,-49,524),(57,-55,516),(89,-55,493)])
    connecting('yaw_to_head_roll','head_yaw','head_roll',[(89,42,486),(89,42,526),(99,28,526),(99,0,526)],5.7)
    ra,mb = port(j,'head_roll',True),port(j,'mouth',False)
    paths = rounded_path([ra[0]+5*ra[1],(99,0,612),(71,0,612),(68,0,639),mb[0]+5*mb[1]],5.7)
    # Mounting bridge for the dorsal head, two M3 through holes accessible below.
    make('head_cheek_bridge','head_roll',[ra,mb], paths,[box((55,-25,637),(76,25,642))],
         [cylinder((62,yy,634),(62,yy,645),1.7) for yy in [-18,18]])
    left,right,nk = port(j,'left_hip_yaw',False),port(j,'right_hip_yaw',False),port(j,'neck_pitch',False)
    paths = rounded_path([left[0]+5*left[1],(-140,60,310),(-140,-60,310),right[0]+5*right[1]])
    paths += rounded_path([(-140,0,310),(-112,0,325),(-35,0,335),(25,0,339),(37,0,345),nk[0]+5*nk[1]],9)
    for yy in [-51,51]:
        paths += rounded_path([(-140,yy,310),(-137,yy,335)])
    make('trunk_bridge',None,[left,right,nk],paths,[box((-146,-54,335),(-128,54,340))],
         [cylinder((-137,yy,333),(-137,yy,342),1.7) for yy in [-38,38]])
    return frame


def main():
    j = joints()
    frame = build_frame(j)
    DEST.mkdir(parents=True,exist_ok=True)
    (DEST/'STL').mkdir(exist_ok=True)
    assembly = cq.Assembly(name='SM30BL_frame_neutral_mm')
    pieces = {}
    for name,(solid,motion) in frame.items():
        file = f'STL/{name}.stl'
        cq.exporters.export(solid,str(DEST/file),tolerance=.06,angularTolerance=.18)
        # OCC can emit collapsed pole facets on spherical elbow fillets.
        mesh = trimesh.load_mesh(DEST/file)
        mesh.update_faces(mesh.nondegenerate_faces())
        mesh.remove_unreferenced_vertices()
        assert mesh.is_volume and len(mesh.split()) == 1, name
        mesh.export(DEST/file)
        assembly.add(solid,name=name)
        pieces[name] = dict(mesh=file, motion=motion, volume_cm3=round(solid.Volume()/1000,4), volume_center=list(solid.Center().toTuple()))
    assembly.export(str(DEST/'frame_links.step'))
    manifest = dict(units='mm',neutral_axes='X forward, Y left, Z up', matrix_convention='row-major matrix acting on homogeneous column vectors; module local bearing/output axis +Z passes (0,0,20). Apply rigid motion for parent to fixed and joint to moving parts.',
                    joints=j,links=pieces,
                    skin_interfaces=dict(torso=[[-137,-38,340],[-137,38,340]],head=[[62,-18,642],[62,18,642]],
                        feet='ankle moving ports; z=17',beak='mouth moving port; x=153'))
    (DEST/'placement.json').write_text(json.dumps(manifest,indent=2)+'\n')
    print('Exported',len(frame),'single solids and',len(j),'module locations')

if __name__=='__main__':
    main()
