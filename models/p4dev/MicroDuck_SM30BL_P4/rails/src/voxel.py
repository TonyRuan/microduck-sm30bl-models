"""Classify rectilinear cell midpoints using the actual STL's planar sections."""
import manifold3d as md
import numpy as np
from shapely import Polygon,contains_xy

def inside_grid(mesh,edges):
    solid=md.Manifold(md.Mesh64(np.ascontiguousarray(mesh.vertices),np.ascontiguousarray(mesh.faces,dtype=np.uint64)))
    if solid.status()!=md.Error.NoError:raise ValueError(solid.status())
    x,y,z=[(a[:-1]+a[1:])/2 for a in edges]
    X,Y=np.meshgrid(x,y,indexing='ij')
    inside=np.zeros((len(x),len(y),len(z)),dtype=bool)
    for i,height in enumerate(z):
        for loop in solid.slice(float(height)).to_polygons():
            if len(loop)>=3:
                inside[:,:,i]^=contains_xy(Polygon(loop),X,Y)
    return inside
