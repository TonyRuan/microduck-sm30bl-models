"""Rebuild the two yaw-swept saddle reliefs from the 42.3 cm CAD and simulation.

Run at any working directory with the mechanical CAD Python environment
(numpy, scipy, trimesh, manifold3d, scikit-image). Millimetres in this file.
"""
from pathlib import Path
import hashlib
import json

import manifold3d as md
import numpy as np
from scipy.ndimage import distance_transform_edt, gaussian_filter
from skimage.measure import marching_cubes
import trimesh

HERE = Path(__file__).resolve().parent
SMALL = HERE.parents[1]
SIM = SMALL / 'simulation'
FRAME = SMALL / 'outputs/frame'
VOXEL_MM = .36
ENVELOPE_MM = 1.30
ANGLE_STEP = .40
TORSO_ORIGIN_MM = np.array([0., 0., 180.])
PETG_KG_PER_MM3 = 1.27e-6


def solid(mesh):
    s = md.Manifold(md.Mesh64(np.ascontiguousarray(mesh.vertices, dtype=float),
                              np.ascontiguousarray(mesh.faces, dtype=np.uint64)))
    if s.status() != md.Error.NoError:
        raise ValueError(s.status())
    return s


def to_mesh(s):
    m = s.to_mesh64()
    return trimesh.Trimesh(vertices=m.vert_properties, faces=m.tri_verts, process=True)


def yaw_rotation(deg):
    a = -np.deg2rad(deg)
    return np.array([[np.cos(a), -np.sin(a), 0.],
                     [np.sin(a), np.cos(a), 0.], [0., 0., 1.]])


def make_tool(saddle, joint, limits, stock_bounds):
    # Only a narrow band adjacent to stock can contribute to its subtraction.
    low = np.floor((stock_bounds[0] - 4.) / VOXEL_MM) * VOXEL_MM
    high = np.minimum(stock_bounds[1] + 4., [np.inf, np.inf, saddle.bounds[1, 2]+4.])
    dims = np.ceil((high-low)/VOXEL_MM).astype(int) + 2
    occupancy = np.zeros(dims, dtype=bool)
    points = saddle.voxelized(VOXEL_MM).fill().points
    points = points[points[:, 2] >= low[2]-2.]
    axis = np.asarray(joint['center'])
    assert joint['axis'] == [0., 0., -1.]
    counts = int(np.ceil((limits[1] - limits[0] + 2.) / ANGLE_STEP)) + 1
    for angle in np.linspace(limits[0]-1., limits[1]+1., counts):
        rotated = (points-axis) @ yaw_rotation(angle).T + axis
        vox = np.rint((rotated-low) / VOXEL_MM).astype(int)
        vox = vox[np.all((vox >= 0) & (vox < dims), axis=1)]
        occupancy[tuple(vox.T)] = True
    # Euclidean offset in mm gives a rounded running clearance. Keep the CAD
    # untouched outside the moving envelope, including all mounting interfaces.
    dist = distance_transform_edt(~occupancy, sampling=VOXEL_MM).astype(np.float32)
    field = ENVELOPE_MM - gaussian_filter(dist, sigma=.65)
    field[[0,-1],:,:] = -2
    field[:,[0,-1],:] = -2
    field[:,:,[0,-1]] = -2
    verts, faces, _, _ = marching_cubes(field, 0., spacing=(VOXEL_MM,)*3, allow_degenerate=False)
    mesh = trimesh.Trimesh(vertices=verts+low, faces=faces, process=True)
    if mesh.volume < 0:
        mesh.invert()
    return solid(mesh).simplify(.035)


def inertial_after_cut(stock, cut, torso):
    mass = torso['mass_kg']
    com = np.array(torso['com_cad_m'])
    inertia = np.array(torso['inertia_about_com_kg_m2'])
    # Express all three inertia tensors about the common CAD origin.
    def shift(x):
        return np.eye(3)*float(x@x) - np.outer(x, x)
    origin_tensor = inertia + mass*shift(com)
    moment = mass*com
    for sign, mesh in [(-1,stock), (1,cut)]:
        m = mesh.volume*PETG_KG_PER_MM3
        c = mesh.center_mass*.001
        cad_tensor = mesh.moment_inertia * PETG_KG_PER_MM3 * 1.e-6
        origin_tensor += sign * (cad_tensor + m*shift(c))
        mass += sign*m
        moment += sign*m*c
    com = moment/mass
    return dict(mass_kg=mass, com_cad_m=com.tolist(),
                inertia_about_com_kg_m2=(origin_tensor-mass*shift(com)).tolist())


def main():
    params = json.loads((SIM/'model/parameters.json').read_text())
    geom = json.loads((SIM/'cad_guard/geometry.json').read_text())
    stock = trimesh.load_mesh(FRAME/'STL/trunk.stl')
    result = solid(stock)
    components = [p['name'] for p in geom['components']]
    with np.load(SIM/'cad_guard/triangles.npz') as arr:
        for side in ('left', 'right'):
            name = f'{side}_hip_roll/F01_fixed_saddle'
            idx = components.index(name)
            raw = trimesh.Trimesh(vertices=arr[f'v{idx}'], faces=arr[f'f{idx}'], process=True)
            assert raw.is_volume
            key = f'{side}_hip_yaw'
            tool = make_tool(raw, geom['joints'][key], params['joints'][key]['joint_range_deg'], stock.bounds)
            result -= tool
    pieces = sorted(result.decompose(), key=lambda p: -p.volume())
    assert sum(max(0.,p.volume()) for p in pieces[1:]) < .2
    mesh = to_mesh(pieces[0])
    assert mesh.is_volume and len(mesh.split()) == 1
    file = HERE/'trunk.stl'
    mesh.export(file)
    mesh = trimesh.load_mesh(file)
    assert mesh.is_volume and len(mesh.split()) == 1
    loss = stock.volume-mesh.volume
    assert 0. < loss < .05*stock.volume
    # Verify the actual STL reduction, not the theoretical cutting tool bounds.
    removed = solid(stock)-solid(mesh)
    # Simplification elsewhere can leave degenerately small slivers; verify
    # the mounting half-space by direct volumetric intersection.
    high_region = md.Manifold.cube([200., 200., 120.]).translate([-100.,-100.,175.])
    material_that_changed_at_mounts = abs((removed ^ high_region).volume())
    assert material_that_changed_at_mounts < 1.e-3, material_that_changed_at_mounts
    orient = np.array(json.loads((FRAME/'print/orientation.json').read_text())['trunk']['local_to_print'])
    printable = mesh.copy()
    printable.apply_transform(orient)
    printable.apply_translation(-printable.bounds[0])
    printable.export(HERE/'trunk_print.stl')
    hull = mesh.convex_hull
    hull.apply_translation(-TORSO_ORIGIN_MM)
    hull.export(HERE/'col_trunk.stl')
    ind = mesh.vertices.mean(axis=0)
    v = ind+(mesh.vertices-ind)*.9999999
    np.savez_compressed(HERE/'trunk_triangles.npz', v=v, f=np.asarray(mesh.faces,dtype=np.int32))
    new_torso = inertial_after_cut(stock,mesh,params['rigid_bodies']['torso'])
    info = dict(revision='bilateral_saddle_running_relief', stock_sha256=hashlib.sha256((FRAME/'STL/trunk.stl').read_bytes()).hexdigest(),
                result_sha256=hashlib.sha256(file.read_bytes()).hexdigest(), stock_volume_mm3=stock.volume,
                result_volume_mm3=mesh.volume, removed_mm3=loss, removed_g=loss*PETG_KG_PER_MM3*1000,
                resulting_body= new_torso, total_mass_kg=params['total_mass_kg'] - loss*PETG_KG_PER_MM3,
                max_source_yaw_step_deg=ANGLE_STEP, voxel_sampling_mm=VOXEL_MM, envelope_radius_mm=ENVELOPE_MM,
                bounds_mm=mesh.bounds.tolist(), print_extents_mm=printable.extents.tolist(),
                removed_volume_above_z175_mm3=material_that_changed_at_mounts, print_triangles=len(mesh.faces),
                print_mesh_closed=mesh.is_volume, print_shells=len(mesh.split()))
    (HERE/'relief.json').write_text(json.dumps(info,indent=2)+'\n')
    print('exported', loss,new_torso['mass_kg'],flush=True)


if __name__ == '__main__':
    main()
