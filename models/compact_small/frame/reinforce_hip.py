"""Form a continuous cross-braced carrier around both hip actuators' occupied sweeps."""
import sys
from pathlib import Path
import numpy as np
import manifold3d as md
from layout import ROOT,OUT,read,dump
from bridges import pp,pbox,frame_box,mesh,cyl,vec,cuboid
from verify import items_for,mesh_solids,motion_maps
from replay import pose_list
sys.path.insert(0,str(ROOT/'compact_small/thigh'))
from reinforce_shin import plane_seats
BASELINE=ROOT/'compact/outputs/frame'

def expand(block,pad):
    return md.Manifold.batch_boolean([block.translate(p) for p in [(0,0,0),(.0,0,pad),(.0,0,-pad),(pad,0,0),(-pad,0,0),(0,pad,0),(0,-pad,0)]],md.OpType.Add)

def build(side,st,ps):
    name=side+'_yaw_roll';sy=1 if side=='left' else -1
    j=st['joints'];r=st['links'][name];motion=r['motion']
    ports=[pp(j,q['joint'],q['local_port']) for q in r['ports']]
    pads=[pbox(p) for p in ports];a,b=[p['center'] for p in ports]
    # Extend in front of and behind the vertical throat, where free volume
    # permits a deep return and a direct diagonal to the lower bolts.
    supports=[frame_box([a[0],sy*10.5,201.],np.eye(3),[26.,8.25,9.]),
              frame_box([a[0]-1.,sy*30,162.],np.eye(3),[30.5,15.,13.]),
              frame_box([b[0]-9.,sy*45,135.],np.eye(3),[19.,9.,10.])]
    blank=md.Manifold.batch_hull(pads+supports)
    # Split centre clearance even as either side yaws about its own vertical axis.
    c=np.array(j[motion]['center'])
    for ang in (-23.,-12.,0,12.,23.):
        theta=np.deg2rad(ang)
        n=sy*np.array([np.sin(theta),np.cos(theta),0])
        off=1.7+float(n@c)-sy*c[1]
        blank=blank.trim_by_plane(n,off)
    bounds=np.array(blank.bounding_box()).reshape((2,3))
    print(name,'blank',round(blank.volume()),flush=True)
    prior=read(BASELINE/'motion-check.json')['isolated'];poses=[{}]
    for k in j:
        lo,hi=[prior[k][q]['last_clear_test_deg'] for q in ['-1','1']]
        ds=sorted(set(range(0,lo-1,-2))|set(range(0,hi+1,2))|{lo,hi},key=abs)
        poses.extend({k:d} for d in ds if d)
    # Sample the same coupled joint-angle set as the previous digital baseline.
    old=read(OUT/'replay-baseline.json')
    positions=pose_list(j)
    # Prior clear samples must stay clear. Deterministically hold out half
    # the population here and validate against all of it afterwards.
    for amp in ['8','12']:
        poses.extend(p for i,p in enumerate(positions[amp]) if not old[amp][i] and i%3==0)
    fixed=blank;obs={};visited=set();pad=.85;cuts=0
    roi=cuboid(bounds[0]-2,bounds[1]+2)
    for ix,pose in enumerate(poses):
        maps=motion_maps(j,pose);inv=np.linalg.inv(maps[motion])
        for item in ps:
            key=item['name']
            if key==name:continue
            tr=(inv@maps[item['motion']])
            uid=(key,tr[:3].round(6).tobytes())
            if uid in visited:continue
            visited.add(uid)
            corners=item['corners']@tr[:3,:3].T+tr[:3,3]
            if np.any(corners.max(0)<bounds[0]-pad) or np.any(corners.min(0)>bounds[1]+pad):continue
            if key not in obs:obs[key]=mesh_solids(item['raw'])
            shape=obs[key].transform(tr[:3].tolist())
            if fixed.min_gap(shape,pad+.02)>pad:continue
            # Keep the intermediate and final BSP sizes bounded. Local beds
            # outside this neighbouring part cannot contribute to the cut.
            shape=shape^roi
            if shape.volume()<.001:continue
            clipped=fixed-expand(shape,pad)
            if fixed.volume()-clipped.volume()>.012:
                fixed=clipped.simplify(.055);cuts+=1
        if ix%60==0:print(name,ix,cuts,round(fixed.volume()),flush=True)
    solids=pads+[fixed]
    controls=[]
    for p in ports:
        n=p['normal']
        for h in p['holes']:
            controls.extend([cyl(h-n*2,h+n*5,1.7),cyl(h+n*3.5,h+n*34,3.02)])
    s=md.Manifold.batch_boolean(solids,md.OpType.Add)-md.Manifold.batch_boolean(controls,md.OpType.Add)
    solids=sorted(s.decompose(),key=lambda q:-q.volume())
    print(name,'pieces',[(round(s.volume()),s.num_tri()) for s in solids[:6]],flush=True)
    m=plane_seats(solids[0].simplify(.05),ports)
    assert m.is_volume and len(m.split())==1
    outfile=OUT/'STL'/(name+'.stl')
    m.export(outfile)
    dump(OUT/(side+'-hip-brace.json'),dict(initial_mm3=round(blank.volume(),2),final_mm3=round(m.volume,2),
         seats=2,swept_running_clearance_mm=pad,samples=len(poses),boolean_cuts=cuts,
         removed_isolated_mm3=[round(s.volume(),3) for s in solids[1:] if s.volume()>1]))
    print('done',name,len(m.faces),round(m.volume),flush=True)
if __name__=='__main__':
    st=read(OUT/'placement.json');ps=items_for(st['joints'])
    for side in sys.argv[1:] or ['left','right']:build(side,st,ps)
