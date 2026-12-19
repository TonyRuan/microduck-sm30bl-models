"""Verify printed bore, land and head access per fastener against the exported surfaces."""
from common import *
from generate import PLACEMENT,shell_datum
PARTS={'torso_left':'body_L','torso_right':'body_R','head_a':'head_R','head_b':'head_L',
       'beak':'lower_bill','left_foot':'left_foot','right_foot':'right_foot'}

def annulus(mesh,center,normal,depths,radius):
    basis=np.array([1.,0.,0.]) if abs(normal[0])<.5 else np.array([0.,1.,0.])
    across=np.cross(normal,basis)
    angles=np.arange(16)*np.pi/8
    ring=radius*(np.cos(angles)[:,None]*basis+np.sin(angles)[:,None]*across)
    return [int(mesh.contains(center+z*normal+ring).sum()) for z in depths]

def accessories():
    """Rear tray through bolts, four press-in face inserts and front panel screws."""
    result={}
    for side,sign in [('L',1),('R',-1)]:
        mesh=trimesh.load_mesh(OUT/f'body_{side}.stl');s=manifold(mesh)
        n=np.array([0.,sign,0.])
        for idx,(x,z) in enumerate([(-64.5,238),(-41.1,198.1)]):
            h=shell_datum([x,sign*46.,z])
            result[f'tray_{side}{idx}']=dict(
                shank_contact_mm3=round((s^cyl(h-.5*n,h+6.01*n,1.49)).volume(),4),
                head_contact_mm3=round((s^cyl(h+6.01*n,h+20*n,2.86)).volume(),4),
                land_points=annulus(mesh,h,n,[.2,2,5.8],2.5))
        head=trimesh.load_mesh(OUT/f'head_{side}.stl');s=manifold(head)
        face=manifold(trimesh.load_mesh(OUT/'face.stl'))
        n=np.array([1.,0.,0.])
        for idx,z in enumerate([124.5,139.]):
            h=to_world([81.25,sign*31.,z])
            result[f'face_{side}{idx}']=dict(
                insert_bore_contact_mm3=round((s^cyl(h-5.35*n,h+8*n,1.94)).volume(),4),
                panel_shank_contact_mm3=round((face^cyl(h-.1*n,h+20*n,1.49)).volume(),4),
                land_points=annulus(head,h,-n,[.3,2,5.],3.))
    (OUT/'accessory_check.json').write_text(json.dumps(result,indent=2)+'\n')
    assert all(row['land_points']==[16,16,16] and
               all(v<.008 for k,v in row.items() if k.endswith('mm3'))
               for row in result.values()),result

def main():
    paths={}
    verdicts={}
    for port,target in PARTS.items():
        m=trimesh.load_mesh(OUT/(target+'.stl'));s=manifold(m)
        p=PLACEMENT['skin_ports'][port];n,u,v=[np.array(p[k]) for k in ('normal','u','v')]
        report=[]
        for h in map(np.array,p['holes']):
            head=cyl(h+3.52*n,h+85*n,2.86)
            shank=cyl(h+.02*n,h+3.5*n,1.5)
            wall=[]
            for z in (.2,3.25):
                # Compare at 2.45 mm radial distance, outside the 1.70 mm bore.
                a=np.arange(16)*2*np.pi/16
                samples=h+z*n+2.45*(np.cos(a)[:,None]*u+np.sin(a)[:,None]*v)
                wall.append(int(m.contains(samples).sum()))
            report.append(dict(shank_contact_mm3=round((s^shank).volume(),4),
                               head_and_driver_contact_mm3=round((s^head).volume(),4),
                               material_on_16_point_rings_near_each_end=wall))
        verdicts[port]=report
    (OUT/'mount_check.json').write_text(json.dumps(verdicts,indent=2)+'\n')
    for k,rr in verdicts.items():
        print(k,[(r['shank_contact_mm3'],r['head_and_driver_contact_mm3'],r['material_on_16_point_rings_near_each_end']) for r in rr])
    assert all(r['shank_contact_mm3']<.008 and r['head_and_driver_contact_mm3']<.008
               and r['material_on_16_point_rings_near_each_end']==[16,16]
               for records in verdicts.values() for r in records),verdicts
    accessories()
if __name__=='__main__':main()
