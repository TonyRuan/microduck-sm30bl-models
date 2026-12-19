"""Rebuild the integrated pilot from the archived walking project and current revision solids."""
import sys, json, shutil, hashlib
import xml.etree.ElementTree as ET
from pathlib import Path
import numpy as np
import trimesh as tm
HERE=Path(__file__).resolve().parent
R=HERE.parent;ROOT=R.parent;C=ROOT/'compact_small';W=C/'walking';T=R/'training'
sys.path.insert(0,str(C/'simulation/model'))
import build_model as b
import gravity,assemble
def read(p):return json.loads(p.read_text())
def write(p,d):p.write_text(json.dumps(d,indent=2,ensure_ascii=False)+'\n')
def hash_file(p):return hashlib.sha256(p.read_bytes()).hexdigest()
# Retain the tested observation pipeline and walk envelope of review_42.
shutil.copytree(ROOT/'review_42/training',T,dirs_exist_ok=True,
    ignore=shutil.ignore_patterns('results','runs','README.md','__pycache__','.DS_Store'))
(T/'runs').mkdir(exist_ok=True);(T/'results').mkdir(exist_ok=True)
parts=read(C/'outputs/assembly/parts.json')
layout=read(C/'outputs/frame/placement.json')
changes={p.stem:p for p in (R/'revisions').glob('*.stl') if '_before_' not in p.stem}
changes['F02_moving_fork']=R/'servo/parts/F02_moving_fork.stl'
assert len(changes)>=10,changes
for k,p in changes.items():shutil.copy2(p,T/'model/assets'/p.name)
byname={}
for p in parts:
    k=p['part']
    if k in changes:
        p['mesh']=str(changes[k].relative_to(ROOT))
        p['step']=str(changes[k].with_suffix('.step').relative_to(ROOT)) if k=='F02_moving_fork' else None
    byname[p['name']]=p
    assert hash_file(ROOT/p['mesh'])==hash_file(T/'model/assets'/(p['part']+'.stl')),k
# Recompute every edited assembly-level convex proxy in its actual body-local frame.
# Tread samples are preserved. Check the feet were modified only above the tread.
origins={None:b.ROOT_MM,**{n:np.array(j['center']) for n,j in layout['joints'].items()}}
proxies={}
def hull(name,t,body):
    path=T/'model/assets'/(name+'.stl')
    assert path.exists()
    h=t.convex_hull
    h.apply_translation(-origins[body])
    h.export(path)
    proxies[name]=hash_file(path)
for p in parts:
    mid=p['part']
    if mid not in changes:continue
    if p['category']=='frame' or mid in ('lower_bill','rear_tray'):
        hull('col_'+mid,b.world_mesh(p),p['motion'])
    if mid.endswith('_foot'):
        foot=b.world_mesh(p)
        def tread(t):
            a=t.vertices[t.vertices[:,2]<2.]
            return set(tuple(v) for v in np.round(a,4))
        assert tread(foot)==tread(tm.load_mesh(W/'model/assets'/(mid+'.stl')))
        hull(mid+'_shell',foot.slice_plane([0,0,4.],[0,0,1.]),p['motion'])
for name,owner,ls in [('torso',None,('body_L','body_R')),('head','head_roll',('head_L','head_R'))]:
    hull('col_'+name+'_shell',tm.util.concatenate([b.world_mesh(byname[k]) for k in ls]),owner)
print('Visuals checked',len(parts),flush=True)
(R/'assembly').mkdir(exist_ok=True)
write(R/'assembly/parts.json',parts)
meta=read(T/'cad_guard/geometry.json')
with np.load(W/'cad_guard/triangles.npz') as old:
    arrays={k:old[k] for k in old.files}
replaced=[]
for i,c in enumerate(meta['components']):
    k=c['name'].split('/')[-1]
    if k not in changes:continue
    p=byname[c['name'].removeprefix('skin/').replace('/','__')]
    assert c['motion']==p['motion']
    t=b.world_mesh(p)
    c['corners_mm']=tm.bounds.corners(t.bounds).tolist()
    cent=t.vertices.mean(axis=0)
    arrays[f'v{i}']=np.ascontiguousarray((t.vertices-cent)*.9999999+cent,dtype=float)
    arrays[f'f{i}']=np.ascontiguousarray(t.faces,dtype=np.int32)
    replaced.append(c['name'])
assert len(replaced)==len(changes)+14
meta.pop('trunk_relief_revision',None)
meta['reviewed_assets']={k:hash_file(v) for k,v in changes.items()}
write(T/'cad_guard/geometry.json',meta)
np.savez_compressed(T/'cad_guard/triangles.npz',**arrays)
print('Mesh guard',len(replaced),flush=True)
measured=read(R/'print/unit_mass_g.json')
hw=read(R/'hardware/mass.json')
items=[a for a in gravity.model(parts,layout,102.) if '_screws_' not in a.name]
kinds={x['name']:x['kind'] for x in hw['lumps']}
items.extend(gravity.Item(x['name'],x['motion'],x['mass_g'],np.array(x['com_mm'])) for x in hw['lumps'])
mass_table=[]
for idx,it in enumerate(items):
    key=byname.get(it.name,{}).get('part')
    if key in measured:
        it=gravity.Item(it.name,it.body,measured[key],it.com_mm)
        items[idx]=it
    if it.name in byname:
        t=b.world_mesh(byname[it.name])
        unit=t.moment_inertia/t.mass*1e-6
    elif it.name=='electronics_allowance':
        dims=np.array([.028,.058,.09])
        unit=np.diag(((dims**2).sum()-dims**2)/12)
    else:unit=np.eye(3)*(.4*.005**2)
    mass_table.append(dict(unit_inertia_m2=unit.tolist(),name=it.name,body=b.body_name(it.body),key=key or ('cargo' if it.name=='electronics_allowance' else kinds[it.name]),sliced=key in measured,mass_g=it.mass_g,com_cad_mm=it.com_mm.tolist()))
assert sum(v['sliced'] for v in mass_table)==86
write(T/'model/mass_table.json',mass_table)
b.mass_items=lambda *args,**kwargs:items
mass=b.inertias(parts,layout)
cfg=read(T/'model/parameters.json')
cfg['cad_configuration_sha256']=b.configuration_sha256(parts)
cfg['rigid_bodies']={b.body_name(k):v for k,v in mass.items()}
cfg['total_mass_kg']=sum(r['mass_kg'] for r in mass.values())
cfg['hip_saddle_running_relief']=hash_file(changes['trunk'])
cfg.pop('unmodelled_hardware_per_servo_g',None)
cfg['hardware_totals_g']=hw['totals_g']
cfg['inertia_method']='Per-part distributed uniform solid geometry scaled to PETG slice mass, A/2 102g case with offset COM, per-joint BOM estimates for screws and wires, test cargo box 250g. See mass_table.json. Estimates only.'
cfg['reviewed_assets']=meta['reviewed_assets']
cfg['control_notes']='50 Hz feedback + bounded residual. Training targets slew limited to 120 degrees/s. PD and torque saturation, no dynamic bus, temperature or measured torque-speed curve. Reference cadence fixed, command speed enters reward.'
cfg['assembly_level_proxies']=proxies
cfg['geometry_notes']='Rebuilt edited assembly hulls and all altered CAD guard triangles. Run fastener_guard.py after rebuilding to retain cargo, M3 shanks and auxiliary hardware. Original contact-pair list, supplementary fine head proxies and tread points retained. Runtime hulls approximate concave brackets. Use full_cad.py for external inter-link surface checks.'
posed,js=gravity.lean(items,layout['joints'],cfg['keyframe']['body_lean_deg'])
loads=gravity.solution(posed,js,gravity.patches(parts))
write(T/'results/static_loads.json',loads)
cfg['keyframe']['expected_com_world_m']=(np.array(loads['com_mm'])*.001).tolist()
xml=ET.parse(T/'model/robot.xml')
for k,row in mass.items():
    org=b.ROOT_MM if k is None else np.array(layout['joints'][k]['center'])
    I=np.array(row['inertia_about_com_kg_m2'])
    el=xml.find('.//body[@name="%s"]/inertial'%b.body_name(k))
    el.set('mass',b.v([row['mass_kg']]))
    el.set('pos',b.v(row['com_cad_m']-org*.001))
    el.set('fullinertia',b.v(I[[0,1,2,0,0,1],[0,1,2,1,2,2]]))
ctrl=[]
for k in cfg['joint_order']:
    j=cfg['joints'][k]
    j['ctrl_stand_rad']=np.radians(j['stand_deg'])+loads['hold_Nm'][k]/j['kp_Nm_per_rad']
    ctrl.append(j['ctrl_stand_rad'])
xml.find('.//key[@name="stand"]').set('ctrl',b.v(ctrl))
xml.write(T/'model/robot.xml',encoding='utf-8',xml_declaration=True)
write(T/'model/parameters.json',cfg)
print('Mass (kg)',cfg['total_mass_kg'],'print (g)',sum(v['mass_g'] for v in mass_table if v['sliced']),'max held',max(map(abs,loads['hold_Nm'].values())),flush=True)
assemble.glb(parts,R/'assembly/SM30BL.glb')
