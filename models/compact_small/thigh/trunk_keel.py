"""Deep center keel under the hip motors, between the two hip anchors and neck."""
from pathlib import Path
import json,sys,hashlib
import numpy as np
import manifold3d as md
from reinforce_shin import C,OUT,pp,pbox,cyl,frame_box,items_for,mesh_solids,motion_maps

def make(keel_tol=6):
    st=json.loads((OUT/'placement.json').read_text());j=st['joints']; row=st['links']['trunk']
    ports=[pp(j,x['joint'],x['local_port']) for x in row['ports']]
    pads=[pbox(p) for p in ports]; ax=np.eye(3)
    def block(x,y,z,rx,ry,rz):return frame_box([x,y,z],ax,[rx,ry,rz])
    def strap(nodes):return [md.Manifold.batch_hull([a,b]) for a,b in zip(nodes,nodes[1:])]
    keel=[]
    # The lower horseshoe uses a 19-26 mm deep beam. Two symmetric rear
    # branches direct forces into the hip screws without crossing an actuator.
    back=block(-30.,0,206.,9.,15.,13.)
    for i,sign in enumerate((1,-1)):
        keel+=strap([pads[i],block(-24,sign*41.5,208,9.,10.,10.),block(-31,sign*22,208,9.,11.,13.),back])
    keel+=strap([back,block(-30.,0,180.,11.,12.,16.),block(-19.,0,154.,12.,13.,15.),
                 block(3.,0,140.,15.,13.,12.),block(31,0,140,15.,14.,12.),
                 block(49.,-1.0,150.,12.,12.,15.),block(53.,-3.,176.,11.,12.,17.),pads[2]])
    # Diagonal shear ribs connect the keel to its rear legs and forward collar.
    # Only stock outside moving envelopes survives; upper cross-bridge is integral.
    for sg in (-1,1):
        keel+=strap([back,block(-15,sg*12,185,8.,6.,12.),block(11,sg*12,161,10.,6.,9.),block(38,sg*9,151,10.,7.,9.)])
    s=md.Manifold.batch_boolean(keel,md.OpType.Add); log=[]; print('raw',s.volume(),flush=True)
    bodybounds=np.array(s.bounding_box()).reshape(2,3)
    base=json.loads((C.parent/'compact/outputs/frame/motion-check.json').read_text())['isolated']
    ps=items_for(j);obs={};seen=set();pose=[{}]
    for k,info in base.items():
        lo,hi=[info[h]['last_clear_test_deg'] for h in ('-1','1')]
        vals={lo,hi}|set(range(0,lo,-keel_tol))|set(range(0,hi,keel_tol))
        pose.extend({k:d} for d in sorted(vals) if d)
    pad=.78
    for q in pose:
        maps=motion_maps(j,q)
        for o in ps:
            k=o['name']
            if k=='trunk':continue
            t=maps[o['motion']];uid=(k,t[:3].round(7).tobytes())
            if uid in seen:continue
            seen.add(uid);w=o['corners']@t[:3,:3].T+t[:3,3]
            if np.any(w.max(0)<bodybounds[0]-pad) or np.any(w.min(0)>bodybounds[1]+pad):continue
            if k not in obs:obs[k]=mesh_solids(o['raw'])
            obj=obs[k].transform(t[:3]);v=(s^obj).volume()
            if v<.08 and s.min_gap(obj,pad+.05)>pad:continue
            exp=('pad',k)
            if exp not in obs:obs[exp]=md.Manifold.batch_boolean([obs[k].translate(d) for d in [(0,0,0),(pad,0,0),(-pad,0,0),(0,pad,0),(0,-pad,0),(0,0,pad),(0,0,-pad)]],md.OpType.Add)
            nxt=s-obs[exp].transform(t[:3])
            if s.volume()-nxt.volume()>.005:
                log.append([q,k,round(s.volume()-nxt.volume(),3)]);s=nxt.simplify(.065)
        if not q:print('neutral',s.volume(),flush=True)
    cuts=[]
    for p in ports:
        n=p['normal']
        for h in p['holes']:cuts.extend([cyl(h-n*3,h+n*5,1.7),cyl(h+n*3.495,h+n*24,3.10)])
    s=md.Manifold.batch_boolean([s,*pads],md.OpType.Add)-md.Manifold.batch_boolean(cuts,md.OpType.Add)
    bits=sorted(s.decompose(),key=lambda b:-b.volume());print('components/cc',[round(g.volume()/1000,2) for g in bits[:6]],flush=True)
    s=bits[0];r=s.to_mesh64();np.savez_compressed('/tmp/md-small-keel-prerelief.npz',vertices=r.vert_properties,faces=r.tri_verts)
    from keel_windows import close_mesh,make as open_windows
    body=close_mesh(s,ports)
    m=close_mesh(open_windows(mesh_solids(body),ports),ports)
    m.export(OUT/row['mesh'])
    result=dict(geometry='Centre keel with two rear returns; cleared symmetric single-axis working sweeps.',volume_mm3=float(m.volume),sha256=hashlib.sha256((OUT/row['mesh']).read_bytes()).hexdigest(),cuts=log)
    (OUT/'trunk_reinforcement.json').write_text(json.dumps(result,indent=2)+'\n')
    return m
if __name__=='__main__':make(int(sys.argv[1]) if len(sys.argv)>1 else 6)
