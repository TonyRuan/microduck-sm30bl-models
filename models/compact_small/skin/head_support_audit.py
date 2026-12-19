"""Audit head-support loads, appearance in orthographic projection and mounting gaps."""
import hashlib
import json
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw
import trimesh

from head_braces import BASE, C, NAMES, mesh_solids, source_path
from verify import items_for, motion_maps


def silhouette(part_meshes, axes, lower, upper, spacing):
    """Rasterize every projected triangle into a shared, conservatively filled mask."""
    dims = np.ceil((upper - lower) / spacing).astype(int) + 3
    image = Image.new('1', tuple(dims))
    pen = ImageDraw.Draw(image)
    for mesh in part_meshes:
        positions = np.rint((mesh.vertices[:, axes] - lower) / spacing).astype(int) + 1
        for triangle in positions[mesh.faces].reshape(-1, 6):
            pen.polygon(triangle.tolist(), fill=1)
    return np.asarray(image)


def main():
    state = json.loads((BASE / 'placement.json').read_text())
    meshes = {item['name']: item['raw'] for item in items_for(state['joints'])}
    originals = [trimesh.load_mesh(source_path(name)) for name in NAMES]
    surfaces = [m for key, m in meshes.items() if key.startswith('skin/') and
                not key.endswith('_foot')]
    final = [meshes[name] for name in NAMES]
    # The comparison includes enclosure and service openings. It excludes
    # motor cases and all other opaque mechanisms common to the two versions.
    points = np.vstack([m.vertices for m in surfaces + originals + final])
    projections = {}
    for view, axes in [('side', [0, 2]), ('front', [1, 2]), ('top', [0, 1])]:
        lo = points.min(0)[axes] - 1
        hi = points.max(0)[axes] + 1
        spacing = .30
        shell = silhouette(surfaces, axes, lo, hi, spacing)
        prior = shell | silhouette(originals, axes, lo, hi, spacing)
        extra = silhouette(final, axes, lo, hi, spacing) & ~prior
        projections[view] = dict(sample_mm=spacing, extra_projected_mm2=round(float(extra.sum()*spacing**2),2),
            reference_mask_area_mm2=round(float(prior.sum()*spacing**2),2))
    case=mesh_solids(meshes['head_roll/REF_SM30BL_case'])
    carrier=mesh_solids(meshes['head_carrier'])
    result=dict(parts={},head_roll_case_to_head_carrier_neutral_gap_mm=round(carrier.min_gap(case,3),5),
        appearance='Neutral print assembly projected against all torso and head shell parts plus original unstiffened carrier footprints. Area counts any additional filled visible silhouette or visible through-hole at 0.30 mm/pixel. Common internal mechanisms, perspective and visibility through translucent material are excluded.',orthographic_projection=projections)
    for name,old,new in zip(NAMES,originals,final):
        path=BASE/state['links'][name]['mesh']
        result['parts'][name]=dict(reference_volume_cm3=round(old.volume/1000,4),final_volume_cm3=round(new.volume/1000,4),
             neutral_bounds_mm=new.bounds.round(3).tolist(),watertight=bool(new.is_volume),sha256=hashlib.sha256(path.read_bytes()).hexdigest())
    # Downstream transforms cancel except for this single roll coordinate.
    roll_link=mesh_solids(meshes['head_yaw_roll'])
    angles=np.arange(-8.25,12.01,.25)
    gap=[]
    for deg in angles:
        frame=motion_maps(state['joints'],{'head_roll':float(deg)})
        matrix=(np.linalg.inv(frame['head_roll'])@frame['head_yaw'])[:3]
        gap.append(carrier.min_gap(roll_link.transform(matrix),4))
    worst=int(np.argmin(gap))
    result['roll_link_to_carrier']=dict(samples=len(angles),angle_step_deg=.25,
        range_deg=[float(angles[0]),float(angles[-1])],minimum_gap_mm=round(float(gap[worst]),5),
        at_deg=float(angles[worst]))
    stiffness={}
    for name in ['head_pitch_yaw','head_yaw_roll','head_carrier']:
        force_report=json.loads((C/'outputs/validation'/('head_link_'+name+'.json')).read_text())
        final_hash=result['parts'][name]['sha256']
        trial=min((r for r in force_report['trials'] if r['file_sha256']==final_hash),key=lambda r:r['pitch_mm'])
        stiffness[name]={c['case']:round(c['peak_displacement_mm']/4,4) for c in trial['cases']}
    result['compliance_context']=dict(force_samples_N={'vertical':5,'lateral':2.5},
        independent_link_peak_displacements_mm=stiffness,
        note_zh='头部横滚扫过 −8.25° 至 +12° 时，两支架在无载刚体模型中的最小间隙为 0.501 mm。分别对两件施加 5 N 竖向力，偏航至横滚连杆和末端头架的最大变形为 0.495 和 0.421 mm。两项变形来自独立夹持工况，位置和方向也可能不同。实际受载的相对间隙需用整机接触模型或装配样机测量。',
        note='The nominal roll-link-to-carrier spacing is unloaded. Separate vertical 5 N peak responses of the yaw-to-roll and last carrier links are comparable to the geometric gap. These are independent force cases at their distal ports; their peak magnitudes alone do not give relative surface displacement or its sign. Loaded clearance requires an assembled/contact deformation model or measurement including printed material, fit and joint play.')
    from head_action_gap import standing_gaps
    result['standing_action_gap']=standing_gaps(state,meshes)
    path=C/'outputs/validation/head_support_geometry.json'
    path.write_text(json.dumps(result,indent=2,ensure_ascii=False)+'\n')
    print(json.dumps(result,indent=2,ensure_ascii=False))


if __name__=='__main__':main()
