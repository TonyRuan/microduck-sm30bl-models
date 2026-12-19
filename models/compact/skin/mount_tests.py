"""Verify printed bore, land and head access per fastener against the exported surfaces."""
from common import *
from generate import PLACEMENT
PARTS={'torso_left':'body_L','torso_right':'body_R','head_a':'head_R','head_b':'head_L',
       'beak':'lower_bill','left_foot':'left_foot','right_foot':'right_foot'}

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
if __name__=='__main__':main()
