"""Check each installed interface screw and short hex bit against its own fabricated receiver."""
import json,sys
import numpy as np
import trimesh,manifold3d as md
from reference import OUT,ROOT
sys.path.insert(0,str(ROOT/'compact_small/frame'))
from verify import mesh_solids

def cyl(h,r,base,n):
    a=trimesh.geometry.align_vectors([0,0,1.],n)
    a[:3,3]=base
    return md.Manifold.cylinder(h,r,r,48).transform(a[:3].tolist())

def main():
    state=json.loads((OUT/'frame/placement.json').read_text());jobs=[]
    for owner,row in state['links'].items(): jobs.append((owner,OUT/'frame'/row['mesh'],row['ports']))
    for t in json.loads((OUT/'thigh/parts.json').read_text()):
        ports=[]
        for p in t['ports']:
            j=state['joints'][p['joint']];sign=1 if p['port']=='fixed+' else -1
            ports.append(dict(joint=p['joint'],local_port=p['port'],normal=(sign*np.array(j['matrix'])[:3,0]).tolist(),holes=p['holes']))
        jobs.append((t['name'],ROOT/t['mesh'],ports))
    shells={'torso_left':'body_L','torso_right':'body_R','head_a':'head_R','head_b':'head_L','beak':'lower_bill','left_foot':'left_foot','right_foot':'right_foot'}
    jobs.extend((o,OUT/'skin'/(o+'.stl'),[state['skin_ports'][k]]) for k,o in shells.items())
    rows=[];bad=[]
    for name,path,ports in jobs:
        body=mesh_solids(trimesh.load_mesh(path))
        for p in ports:
            n=np.array(p['normal'])
            for ix,h in enumerate(p['holes']):
                v=np.array(h)
                # Full maximum low-head envelope, then a slim 2mm across-flats
                # key bounded by a 1.16mm-radius cylinder behind the screw.
                head=cyl(1.64,2.84,v+3.51*n,n)
                bit=cyl(15.,1.16,v+5.16*n,n)
                volumes=[round(max(0.,(body^s).volume()),4) for s in (head,bit)]
                row=dict(part=name,joint=p['joint'],port=p['local_port'],hole=ix+1,screw_head_mm3=volumes[0],driver_mm3=volumes[1])
                rows.append(row)
                if max(volumes)>.03:bad.append(row)
    rec=dict(method='Physical receiver only. 5.68mm diameter ×1.64mm low head; 2mm hex stub represented by 1.16mm radius over 15mm after head, on registered pad with 3.5mm grip. Assumes prefastening of module/bridge subassemblies before final enclosure. Does not prove full assembled service access.',checked=len(rows),flagged=bad,records=rows)
    (OUT/'validation/螺钉工具通道.json').write_text(json.dumps(rec,ensure_ascii=False,indent=2)+'\n')
    print(len(rows),'holes, flags',len(bad),bad[:12],flush=True)

if __name__=='__main__':main()
