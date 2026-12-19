"""Rigid-plate FE tip response under the fitted standing-action interface wrenches."""
import json,sys,hashlib
import numpy as np
from reference import OUT,ROOT
sys.path.insert(0,str(ROOT/'compact_small/thigh'))
from bridge_stiffness import run

def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()

def main():
    layout=json.loads((OUT/'frame/placement.json').read_text())
    paths=json.loads((OUT/'validation/端口静载.json').read_text())['sampled']
    res={}
    cached=[]
    for pattern in ('bridge_stiffness_*.json','head_link_*.json','hip_brace_*.json','action_stiffness_*.json'):
        for record in (OUT/'validation').glob(pattern):
            cached.extend(json.loads(record.read_text()).get('trials',[]))
    for n,series in paths.items():
        components=('neck_front','neck_rear') if n=='neck_rear' else (n,)
        matrices=[];hashes={};pitches={}
        for part in components:
            p=OUT/'frame'/layout['links'][part]['mesh'];sha=digest(p);hashes[part]=sha
            matches=[v for v in cached if v.get('file_sha256')==sha and v.get('common_carriage_stiffness_N_mm_rad')]
            if matches:
                r=min(matches,key=lambda v:v['pitch_mm'])
            else:
                r=run('compact_small',part,1.4)
                (OUT/'validation'/('action_stiffness_'+part+'.json')).write_text(json.dumps(dict(trials=[r]),indent=2)+'\n')
            pitches[part]=r['pitch_mm']
            matrices.append(np.array(r['common_carriage_stiffness_N_mm_rad']))
            if part.startswith('neck_'):
                origin=np.mean([layout['links'][k]['ports'][1]['center'] for k in ('neck_front','neck_rear')],axis=0)
            else:
                origin=np.array(r['rigid_patch_origin_neutral_xyz_mm'])
        K=sum(matrices);old_origin=np.array(layout['links'][n]['ports'][-1]['center']);vals=[]
        for row in series:
            force=np.array(row['neutral_coordinates_force_N']);moment=np.array(row['neutral_coordinates_moment_Nmm'])
            moment=moment+np.cross(old_origin-origin,force)
            delta=np.linalg.solve(K,np.r_[force,moment])
            vals.append(dict(action=row['action'],q_deg=row['q_deg'],port_translation_mm=round(float(np.linalg.norm(delta[:3])),4),
                port_rotation_deg=round(float(np.degrees(np.linalg.norm(delta[3:]))),4),component_delta_mm_rad=delta.round(6).tolist()))
        res[n]=dict(max_translation=max(vals,key=lambda r:r['port_translation_mm']),max_rotation=max(vals,key=lambda r:r['port_rotation_deg']),hashes=hashes,pitches_mm=pitches)
        print(n,res[n]['max_translation']['port_translation_mm'],res[n]['max_rotation']['port_rotation_deg'],flush=True)
    doc=dict(method='Nominal quasi-static A/2 stance-action interface wrenches, local port centroid, loads from distal masses and ground reaction. Apply to six-DOF stiffness condensed at rigid four-bolt terminal lands of isotropic dense PETG FE model, origin in neutral global frame. Two neck links act in parallel about upper carriage midpoint. No joint/bolt play, anisotropy, motor/compliance feedback, fatigue or dynamics.',ports=res)
    (OUT/'validation/工作载荷下连杆变形.json').write_text(json.dumps(doc,ensure_ascii=False,indent=2)+'\n')

if __name__=='__main__':main()
