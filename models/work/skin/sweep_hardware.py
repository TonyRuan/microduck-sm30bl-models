"""Screen mounted skin fasteners against adjacent static joint hardware through motion."""
import json
import numpy as np
from trimesh.transformations import rotation_matrix
from check_skin import BASE, FRAME, G, Part, collisions, mounted_hardware, skins
from geometry import post

if __name__=="__main__":
    hardware = [p for p in mounted_hardware() if "shank" in p.name or "flush_head" in p.name]
    report={}
    for name, joint in [("left_foot","left_ankle"),("right_foot","right_ankle"),("beak","mouth")]:
        j=FRAME["joints"][joint]
        fixed=[p for p in G if p.name.startswith(joint+"/") and p.motion !=joint]
        moving=[p for p in hardware if p.name.startswith(name)]
        # Driver-access rods above the finished part are absent during rotation.
        hits=[]
        for angle in range(round(j["original_range_deg"][0]),round(j["original_range_deg"][1])+1):
            A=rotation_matrix(np.deg2rad(angle),j["axis"],j["center"])
            m=[Part(p.name,p.geom.transform(A[:3,:]),None) for p in moving]
            hit=collisions(m,fixed)
            if hit:hits.append({"angle_deg":angle,"pairs":hit})
        report[joint]={"sample_deg":1,"angles_with_collisions":hits}
        print(joint,len(hits),[i["angle_deg"] for i in hits[:4]],[i["angle_deg"] for i in hits[-4:]])
    (BASE/"skin/fastener_sweep.json").write_text(json.dumps(report,indent=2)+"\n")
