"""Fixed-architecture scale comparison, not a search for the theoretical minimum."""
import itertools
import numpy as np
import trimesh
import manifold3d as md
from layout import ROOT,OUT,create,OPTIONS,read,dump
from verify import mesh_solids
def main():
    base=ROOT/'compact/outputs/joint'
    paths=[base/d['mesh'] for d in read(base/'joint_parts.json')['parts'].values()]
    paths += [base/(x+'.stl') for x in ('fixed_hardware','moving_hardware','rear_plugs')]
    part=md.Manifold.batch_boolean([mesh_solids(trimesh.load_mesh(p)) for p in paths],md.OpType.Add)
    result=[]
    for k in [1.0,1.5,1.8]:
        j=create(k,OPTIONS)
        mod={n:part.transform(r['matrix'][:3]) for n,r in j.items()}
        pairs={}
        for a,b in itertools.combinations(j,2):
            vol=(mod[a]^mod[b]).volume()
            if vol>.008:pairs[a+' | '+b]=round(vol,3)
        result.append(dict(uniform_scale=k,overlap_pairs=len(pairs),volumes_mm3=pairs))
    dump(OUT/'scale-check.json',dict(scope='Same actuator widths, FDM shells, clocking, axial slides, 6 mm posterior hip yaw offset and 7 mm rightward head yaw offset at each scale. Fixed and moving metal hardware protrusions and socket clearances included. Inter-module solid intersections at neutral with unchanged placement strategy; no skins or links in this comparison.',results=result))
    for r in result:
        biggest=max(r['volumes_mm3'].items(),key=lambda t:t[1]) if r['overlap_pairs'] else None
        print(r['uniform_scale'],r['overlap_pairs'],biggest)
if __name__=='__main__':main()
