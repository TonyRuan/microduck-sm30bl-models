"""Overlay a removable load-carrying skid on the complete 15-axis duck XML."""
from pathlib import Path
import json,hashlib,xml.etree.ElementTree as ET
import numpy as np

D=Path(__file__).resolve().parent
B=D.parent
A=B.parents[1]/'agile_hardware'
fmt=lambda a:' '.join('%.15g'%float(v) for v in a)

def apply(doc,folder=None):
    """Mutate an ElementTree/Element in-place. All substituted mesh paths are absolute.

    The caller owns serialization and final mesh-path rewriting. 'folder' is accepted
    for compatibility with the batch builder; the supplied CAD stays in ../cad.
    """
    root=doc.getroot() if hasattr(doc,'getroot') else doc
    asset=root.find('asset')
    body=root.find('.//body[@name="head_roll_link"]')
    if body is None or body.find('geom[@name="vis_head_R"]') is None:
        raise ValueError('An intact agile_hardware/model/full.xml head is required.')
    if asset.find('mesh[@name="guard"]') is not None:raise ValueError('Skid already applied')
    props=json.loads((D/'properties.json').read_text())
    paths={k:B/'cad'/(k+'.stl') for k in props['sha256']}
    for k,path in paths.items():
        if hashlib.sha256(path.read_bytes()).hexdigest()!=props['sha256'][k]:
            raise ValueError('Mesh changed; run sim/derive.py with the CAD environment')
    pos=np.fromstring(body.find('geom[@name="vis_head_R"]').get('pos'),sep=' ')
    assert np.allclose(pos,[-.0160724876,.00018,-.361216752])
    inertia=body.find('inertial')
    mass=float(inertia.get('mass'))
    x0=np.fromstring(inertia.get('pos'),sep=' ')
    xx,yy,zz,xy,xz,yz=np.fromstring(inertia.get('fullinertia'),sep=' ')
    I=np.array([[xx,xy,xz],[xy,yy,yz],[xz,yz,zz]])
    contributions=[(mass,x0,I)]
    for row in props['parts']:
        m=row['mass_g']*.001
        contributions.append((m,pos+np.array(row['com_cad_mm'])*.001,m*np.array(row['unit_inertia_m2'])))
    newmass=sum(w for w,_,_ in contributions)
    com=sum(w*x for w,x,_ in contributions)/newmass
    total=np.zeros((3,3))
    for w,x,local in contributions:
        u=x-com
        total+=local+w*((u@u)*np.eye(3)-np.outer(u,u))
    lam=np.linalg.eigvalsh(total)
    assert lam[0]>0 and lam[-1]<sum(lam[:2])
    assert abs((newmass-mass)*1000-props['delta_g'])<1e-8
    inertia.set('mass',fmt([newmass]));inertia.set('pos',fmt(com))
    inertia.set('fullinertia',fmt(total[[0,1,2,0,0,1],[0,1,2,1,2,2]]))
    asset.find('mesh[@name="head_R"]').set('file',str(paths['head_R']))
    for k,color in [('guard','.04 .46 .43 1'),('spacers','.67 .67 .68 1'),('bolts','.28 .28 .29 1')]:
        ET.SubElement(asset,'mesh',name=k,file=str(paths[k]),scale='.001 .001 .001',maxhullvert='96')
        ET.SubElement(body,'geom',{'name':'vis_'+k,'mesh':k,'class':'art','pos':fmt(pos),'rgba':color})
    for side,y in [('L',.087),('R',-.087)]:
        ET.SubElement(body,'geom',{'name':'col_guard_'+side,'class':'proxy','type':'cylinder',
                    'pos':fmt(pos+[.147,y,.320]),'size':'.008 .005','zaxis':'0 1 0'})
    return dict(mass_delta_g=props['delta_g'],head_roll_mass_kg=newmass,com_local_m=com.tolist(),
                inertia_kg_m2=total.tolist(),principal_kg_m2=lam.tolist(),ground_proxies=['col_guard_L','col_guard_R'])

if __name__=='__main__':
    import mujoco as mj
    src=A/'model/full.xml'
    doc=ET.parse(src)
    for v in doc.findall('asset/mesh'):
        v.set('file',str((src.parent/v.get('file')).resolve()))
    stats=apply(doc,D)
    model=mj.MjModel.from_xml_string(ET.tostring(doc.getroot(),encoding='unicode'))
    assert model.nu==15
    d=mj.MjData(model)
    mj.mj_resetDataKeyframe(model,d,model.key('stand').id)
    mj.mj_forward(model,d)
    x0=d.qpos.copy()
    stats.update(stand_contact_centers_m={k:d.geom(k).xpos.tolist() for k in stats['ground_proxies']})
    for k in stats['ground_proxies']:
        g=model.geom(k)
        assert g.contype[0]&model.geom('ground').conaffinity[0]
    mj.mj_step(model,d,nstep=2000)
    assert not d.warning.number.any()
    stats.update(mass_kg=float(model.body_mass.sum()),stand_2s_translation_mm=((d.qpos[:3]-x0[:3])*1000).tolist(),
                 stand_2s_max_hinge_drift_deg=float(max(abs(np.degrees(d.qpos[7:]-x0[7:])))),
                 warning_count=int(d.warning.number.sum()),final_root_z_m=float(d.qpos[2]))
    # Synthetic geometry test only: no stepping, no claim of load capacity.
    stats['forced_0p1mm_touch']={}
    for deg in [75,85,90,95]:
        mj.mj_resetDataKeyframe(model,d,model.key('stand').id)
        d.qpos[3:7]=[np.cos(np.radians(deg/2)),0,np.sin(np.radians(deg/2)),0]
        mj.mj_forward(model,d)
        d.qpos[2]+=.0079-d.geom('col_guard_L').xpos[2]
        mj.mj_forward(model,d)
        ground=model.geom('ground').id
        near={}
        for c in d.contact:
            if ground not in c.geom: continue
            name=model.geom(int(sum(c.geom)-ground)).name
            near[name]=min(near.get(name,0.),float(1000*c.dist))
        assert all(abs(near[k]+.1)<1.e-7 for k in stats['ground_proxies'])
        if deg<=90:assert set(near)==set(stats['ground_proxies'])
        stats['forced_0p1mm_touch'][deg]=near
    (D/'stand.json').write_text(json.dumps(stats,indent=2)+'\n')
    print(stats)
