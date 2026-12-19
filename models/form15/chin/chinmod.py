"""Overlay a fixed upper bill lip on the complete 15-axis duck XML."""
from pathlib import Path
import json,hashlib,xml.etree.ElementTree as ET
import numpy as np

D=Path(__file__).resolve().parent
B=D
A=B.parents[1]/'agile_hardware'
fmt=lambda a:' '.join('%.15g'%float(v) for v in a)

def apply(doc,folder=None):
    """Mutate an ElementTree/Element in-place. All substituted mesh paths are absolute.

    The caller owns serialization and final mesh-path rewriting. 'folder' is accepted
    for compatibility with the batch builder; the supplied CAD stays in cad.
    """
    root=doc.getroot() if hasattr(doc,'getroot') else doc
    asset=root.find('asset')
    body=root.find('.//body[@name="head_roll_link"]')
    if body is None or body.find('geom[@name="vis_head_R"]') is None:
        raise ValueError('An intact agile_hardware/model/full.xml head is required.')
    if body.find('geom[@name="col_chin_L"]') is not None:raise ValueError('Skid already applied')
    props=json.loads((D/'properties.json').read_text())
    paths={k:B/'cad'/(k+'.stl') for k in props['sha256']}
    for k,path in paths.items():
        if hashlib.sha256(path.read_bytes()).hexdigest()!=props['sha256'][k]:
            raise ValueError('Mesh changed; run derive.py with the CAD environment')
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
    for side,y in [('L',.06412),('R',-.06412)]:
        k='head_'+side
        asset.find('mesh[@name="'+k+'"]').set('file',str(paths[k]))
        ET.SubElement(body,'geom',{'name':'col_chin_'+side,'class':'proxy','type':'cylinder','pos':fmt(pos+[.1465,y,.336]),'size':'.006 .005','zaxis':'0 1 0'})
    return dict(mass_delta_g=props['delta_g'],head_roll_mass_kg=newmass,com_local_m=com.tolist(),inertia_kg_m2=total.tolist(),principal_kg_m2=lam.tolist(),ground_proxies=['col_chin_L','col_chin_R'])
def components():
    return [dict(key='skin/'+k,body='head_roll_link',stl=str(D/'cad'/f'{k}.stl')) for k in ['head_L','head_R']]
def support_components():
    return [dict(key='guard',body='head_roll_link',stl=str(D/'cad/contact_only.stl'))]
if __name__=='__main__':
    import mujoco as mj
    xml=A/'model/full.xml'
    doc=ET.parse(xml)
    for el in doc.findall('asset/mesh'):el.set('file',str((xml.parent/el.get('file')).resolve()))
    result=apply(doc)
    m=mj.MjModel.from_xml_string(ET.tostring(doc.getroot(),encoding='unicode'))
    print(m.body_mass.sum(),m.nu,result)
