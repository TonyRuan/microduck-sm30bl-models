"""Orient the five polymer joint parts and bearing fit coupon on a build plane."""
import json
from pathlib import Path

import numpy as np
import trimesh

BASE = Path(__file__).resolve().parents[2] / "outputs" / "joint"
TURNS = {"J01_fixed_cradle": 180, "J02_moving_spine": -90, "J03_drive_arm": 0,
         "J05_fixed_port": 90, "J06_bearing_retainer": 180, "FIT_bearing_coupon": 0}


def main():
    destination = BASE / "print"
    destination.mkdir(exist_ok=True)
    details = {}
    for name, degrees in TURNS.items():
        part = trimesh.load_mesh(BASE / (name + ".stl"))
        rotation = trimesh.transformations.rotation_matrix(np.deg2rad(degrees), [1,0,0])
        part.apply_transform(rotation)
        shift = -part.bounds[0]
        part.apply_translation(shift)
        rotation[:3,3] += shift
        if not part.is_volume:
            raise ValueError("Non-solid print mesh: " + name)
        part.export(destination / (name + ".stl"))
        bed = part.triangles[:,:,2].max(axis=1) < 0.01
        details[name] = {"x_rotation_deg":degrees, "local_to_print":np.round(rotation,6).tolist(),
                         "extents_mm":np.round(part.extents,2).tolist(),
                         "bed_face_area_mm2":round(float(part.area_faces[bed].sum()),2)}
    (destination / "orientations.json").write_text(json.dumps(details,indent=2)+"\n")


if __name__ == "__main__":
    main()
