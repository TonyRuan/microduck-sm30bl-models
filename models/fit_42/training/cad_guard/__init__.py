"""Opt-in CPU CAD surface-intersection audit for the 15-joint MicroDuck assembly."""
from pathlib import Path
import json

import numpy as np


class CadGuard:
    """Return cross-link CAD surface intersections at a sampled joint pose (radians)."""

    def __init__(self):
        import fcl

        self.fcl = fcl
        folder = Path(__file__).resolve().parent
        data = json.loads((folder / "geometry.json").read_text())
        joints = data["joints"]
        self.joint_names = tuple(joints)
        ids = {None: 0, **{name: i + 1 for i, name in enumerate(joints)}}
        self.parents = [ids[j["parent"]] for j in joints.values()]
        self.centers = np.array([j["center"] for j in joints.values()])
        axes = np.array([j["axis"] for j in joints.values()])
        self.skew = np.zeros((len(axes), 3, 3))
        self.skew[:, 0, 1], self.skew[:, 0, 2] = -axes[:, 2], axes[:, 1]
        self.skew[:, 1, 0], self.skew[:, 1, 2] = axes[:, 2], -axes[:, 0]
        self.skew[:, 2, 0], self.skew[:, 2, 1] = -axes[:, 1], axes[:, 0]
        self.skew2 = self.skew @ self.skew
        components = data["components"]
        self.names = [c["name"] for c in components]
        self.node = np.array([ids[c["motion"]] for c in components])
        corners = np.array([c["corners_mm"] for c in components])
        self.mid = (corners.max(axis=1) + corners.min(axis=1)) / 2.
        self.half = (corners.max(axis=1) - corners.min(axis=1)) / 2.
        self.pairs = np.array([
            (a,b) for a, ca in enumerate(components) for b in range(a + 1,len(components))
            if ca["motion"] != components[b]["motion"]
            and not (ca["module"] is not None and ca["module"] == components[b]["module"])
        ], dtype=int)
        self.objects = []
        with np.load(folder / "triangles.npz", allow_pickle=False) as arr:
            for i in range(len(components)):
                verts, faces = arr[f"v{i}"], arr[f"f{i}"]
                bvh = fcl.BVHModel()
                bvh.beginModel(len(verts), len(faces))
                bvh.addSubModel(verts, faces)
                bvh.endModel()
                self.objects.append(fcl.CollisionObject(bvh))
        self.request = fcl.CollisionRequest(num_max_contacts=1, enable_contact=False)

    def contacts(self, q_rad):
        """Moving CAD pairs only. The ground and inter-sample motion are outside this test."""
        q = np.asarray(q_rad, dtype=float)
        if q.shape != (len(self.joint_names),) or not np.isfinite(q).all():
            raise ValueError("Expected 15 finite CAD joint angles in radians")
        rotations = np.eye(3) + np.sin(q)[:,None,None]*self.skew + (1-np.cos(q))[:,None,None]*self.skew2
        deltas = self.centers - np.einsum("nij,nj->ni",rotations,self.centers)
        rotation = np.empty((len(q)+1,3,3)); rotation[0] = np.eye(3)
        offset = np.zeros((len(q)+1,3))
        for i,parent in enumerate(self.parents):
            rotation[i+1] = rotation[parent] @ rotations[i]
            offset[i+1] = offset[parent] + rotation[parent] @ deltas[i]
        r, t = rotation[self.node], offset[self.node]
        mid = np.einsum("nij,nj->ni",r,self.mid) + t
        half = np.einsum("nij,nj->ni",np.abs(r),self.half)
        lo, hi = mid-half, mid+half
        a, b = self.pairs.T
        # Original assembly's broad phase in mm. A zero-thickness touch is nominal contact.
        overlap = np.all(np.minimum(hi[a],hi[b]) - np.maximum(lo[a],lo[b]) > .0002, axis=1)
        candidates = self.pairs[overlap]
        transforms = [self.fcl.Transform(R,T) for R,T in zip(rotation,offset)]
        for i in np.unique(candidates):
            self.objects[i].setTransform(transforms[self.node[i]])
        return [(self.names[a],self.names[b]) for a,b in candidates if self.fcl.collide(
            self.objects[a], self.objects[b], self.request, self.fcl.CollisionResult()
        )]
