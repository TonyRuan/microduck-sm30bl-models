"""Printable contours and fastener features in millimetres; all functions retain the assembly frame."""
import json
from pathlib import Path

import manifold3d as mf
import numpy as np
import trimesh
from scipy.spatial import ConvexHull, HalfspaceIntersection

ROOT = Path(__file__).resolve().parents[2]
UPSTREAM = ROOT / "sources" / "microduck"
VISUALS = json.loads((UPSTREAM / "neutral-geometry.json").read_text())["visual_parts"]
Solid = mf.Manifold


def original_points(mesh):
    instance = next(item for item in VISUALS if item["mesh"] == mesh)
    data = trimesh.load_mesh(UPSTREAM / "assets" / (mesh + ".stl"))
    data.apply_scale(1000)
    data.apply_transform(instance["matrix"])
    return data.vertices


def support_planes(points, subdivisions=2):
    # Directional support of the official exterior, plus exact axial extrema.
    dirs = np.vstack([trimesh.creation.icosphere(subdivisions=subdivisions).vertices,
                      np.eye(3), -np.eye(3)])
    dirs = np.unique(np.round(dirs, 9), axis=0)
    hull = points[ConvexHull(points).vertices]
    supports = np.max(hull @ dirs.T, axis=0)
    return dirs, supports, hull.mean(axis=0)


def support_solid(planes, inward=0):
    normals, supports, center = planes
    equations = np.column_stack((normals, inward - supports))
    corner_points = HalfspaceIntersection(equations, center).intersections
    return Solid.hull_points(corner_points)


def cover(points, thickness, trim_z):
    planes = support_planes(points, 3)
    outside = support_solid(planes)
    inside = support_solid(planes, thickness)
    return (outside - inside).trim_by_plane((0, 0, 1), trim_z), outside


def cube(low, high):
    low, high = np.array(low), np.array(high)
    return Solid.cube(high - low).translate(low)


def post(x, y, low, high, radius):
    return Solid.cylinder(high - low, radius, radius, 40).translate((x, y, low))


def cone(x, y, low, high, r1, r2):
    return Solid.cylinder(high - low, r1, r2, 40).translate((x, y, low))


def mesh_body(solid):
    data = solid.to_mesh64()
    return trimesh.Trimesh(vertices=data.vert_properties[:, :3], faces=data.tri_verts,
                           process=True)


def polygon_prism(contour, z0, z1):
    low = np.column_stack((contour, np.full(len(contour), z0)))
    high = np.column_stack((contour, np.full(len(contour), z1)))
    return Solid.hull_points(np.vstack([low, high]))


def skin_export(solid, name, folder):
    mesh = mesh_body(solid)
    pieces = [m for m in mesh.split(only_watertight=False) if abs(m.volume) > 0.001]
    if len(pieces) != 1 or not mesh.is_volume:
        raise ValueError(f"{name}: {len(pieces)} components, volume={mesh.volume}, watertight={mesh.is_watertight}")
    folder.mkdir(exist_ok=True, parents=True)
    mesh.export(folder / (name + ".stl"))
    return dict(part=name, volume_cm3=round(mesh.volume / 1000, 2), bounds_mm=np.round(mesh.bounds, 3).tolist())
