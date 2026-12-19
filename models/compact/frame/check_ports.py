"""Confirm through-holes and screw bearing lands on each final frame-link STL."""
import numpy as np
import trimesh
from layout import OUT,read,dump
def main():
    st=read(OUT/'placement.json')
    results=[]
    for name,link in st['links'].items():
        m=trimesh.load_mesh(OUT/link['mesh'])
        for p in link['ports']:
            n,u,v=np.array(p['normal']),np.array(p['u']),np.array(p['v'])
            h=np.array(p['holes'])
            bores=np.vstack([h+z*n for z in [.25,1.75,3.25]])
            lands=np.vstack([h+2.5*(u*np.cos(t)+v*np.sin(t))+z*n for t in np.linspace(0,np.pi*2,8,endpoint=False) for z in [.35,3.2]])
            b=m.contains(bores);s=m.contains(lands)
            results.append(dict(link=name,port=p['joint']+'/'+p['local_port'],bores_open=bool(not b.any()),
                                material_samples=int(s.sum()),expected=len(s)))
    result=dict(ports=len(results),holes=4*len(results),checks=results,
                model='4 hole centerlines checked at 0.25/1.75/3.25mm through 3.5mm pad. Eight azimuths x 2 axial stations checked at 2.5mm radius per M3 head land.')
    dump(OUT/'port-check.json',result)
    print('ports',len(results),'failed',[r for r in results if not r['bores_open'] or r['material_samples']!=r['expected']])
if __name__=='__main__':main()
