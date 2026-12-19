"""Solid interference checks for the skin, shaft access and wrench engagement in the neutral assembly."""
import itertools, json
from dataclasses import dataclass
from pathlib import Path
import numpy as np
import manifold3d as mf
import trimesh
from geometry import ROOT, Solid, mesh_body, post, cone

BASE = ROOT / "outputs"
JOINT = json.loads((BASE / "joint/joint_parts.json").read_text())["parts"]
FRAME = json.loads((BASE / "frame/placement.json").read_text())
I = np.eye(4)


def getmesh(f):
    m=trimesh.load_mesh(f)
    s=mf.Manifold(mf.Mesh64(np.ascontiguousarray(m.vertices),np.ascontiguousarray(m.faces,dtype=np.uint64)))
    if str(s.status()) != "No error":
        raise ValueError(f"{f}: {s.status()}")
    return s


@dataclass
class Part:
    name: str
    geom: Solid
    motion: str | None


def ab(s):
    return np.array(s.bounding_box()).reshape(2,3)


def intersect(a,b,tol=0.001):
    if np.any(np.minimum(ab(a)[1],ab(b)[1])-np.maximum(ab(a)[0],ab(b)[0]) < tol):
        return 0.
    return max(0.,(a^b).volume())


skinlinks=dict(torso=None,head="head_roll",beak="mouth",left_foot="left_ankle",right_foot="right_ankle")
skins=[Part(n,getmesh(BASE/"skin"/(n+".stl")),link) for n,link in skinlinks.items()]
G=[Part(n,getmesh(BASE/"frame"/v["mesh"]),v["motion"]) for n,v in FRAME["links"].items()]
joint_solids={n:getmesh(BASE/"joint"/(n+".stl")) for n in JOINT}
for joint,v in FRAME["joints"].items():
    for n,s in joint_solids.items():
        geom=s.transform(np.array(v["matrix"])[:3,:])
        G.append(Part(joint+"/"+n,geom,v["parent"] if JOINT[n]["group"]=="fixed" else joint))


def collisions(active,others):
    return [(a.name,b.name,round(vol,3)) for a,b in itertools.product(active,others)
            if a.name!=b.name and (vol:=intersect(a.geom,b.geom))>.01]


def mounted_hardware():
    probes = []
    # Socket screw heads enter from above. Covers include a 5 mm shoulder.
    for n,x,y,z in [("torso",-137,y,340) for y in (-38,38)]+[("head",62,y,642) for y in (-18,18)]:
        probes.append(Part(n + "_drive_" + str(y),post(x,y,z+5.1,z+92,3.0),None))
        probes.append(Part(n + "_shank_" + str(y),post(x,y,z-9,z+5.1,1.5),None))
        probes.append(Part(n + "_nut_washer_" + str(y),post(x,y,z-8,z-5.05,3.3),None))
    for side,yc in (("left",60),("right",-60)):
        for x,dy in itertools.product((-6,6),repeat=2):
            y=yc+dy; stem=f"{side}_foot_{x}_{dy}"
            probes.append(Part(stem+"_shank",post(x,y,11.7,20.4,1.5),None))
            probes.append(Part(stem+"_flush_head",cone(x,y,20.2,21.7,1.5,3.0),None))
    for z,y in itertools.product((633,645),(-6,6)):
        probes.append(Part(f"beak_shank_{z}_{y}",Solid.cylinder(8.7,1.5,1.5,40).rotate((0,90,0)).translate((149.6,y,z)),None))
        probes.append(Part(f"beak_flush_head_{z}_{y}",Solid.cylinder(1.5,3.0,1.5,40).rotate((0,90,0)).translate((148.3,y,z)),None))
    return probes


if __name__=="__main__":
    report={}
    report["neutral_skin_pair_overlaps_mm3"]=collisions(skins,skins+G)
    report["hardware_conflicts_mm3"]=collisions(mounted_hardware(),skins+G)
    # Contact distance between top and bottom bill is evaluated on the tray region.
    # The trim excludes the mounting columns and flange from the measurement.
    head=skins[1].geom.trim_by_plane((1,0,0),153)
    jaw=skins[2].geom
    swept=[]
    h=np.array(FRAME["joints"]["mouth"]["center"])
    for deg in np.arange(-5.,30.01,1):
        moving=jaw.translate(-h).rotate((0,deg,0)).translate(h)
        g=head.min_gap(moving,60)
        swept.append({"mouth_deg":int(deg),"gap_mm":round(g,3),"overlap_mm3":round(intersect(head,moving),3)})
    report["beak_sweep"]=swept
    out=BASE/"skin/checks.json"
    out.write_text(json.dumps(report,indent=2)+"\n")
    print(json.dumps({**report,"beak_sweep":[swept[0],swept[5],swept[-1]]},indent=2))
