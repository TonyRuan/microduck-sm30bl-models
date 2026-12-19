from tools_head import *
def largest(stock):return max(stock.decompose(),key=lambda v:v.volume())
def axial_cut(stock,d,cut,buff=.35,lim=None):
    M=tm.geometry.align_vectors(np.array(d)/np.linalg.norm(d),[0,0,1])
    ref=stock.transform(M[:3].tolist());shape=cut.transform(M[:3].tolist())
    b=ref.bounding_box()
    upper=float(b[5]+5)
    original=shape.bounding_box()
    lo=original[2]-buff if lim is None else lim
    section=shape.project().offset(buff+.04,quality=12).simplify(.03)
    c=section.extrude(upper-lo).translate([0,0,lo])
    return c.transform(np.linalg.inv(M)[:3].tolist())
def baseline(name):return solid(tm.load_mesh(PREV/(name+'.stl')))
def verify(name,stock,cut,verbose=False):
    remain=stock-cut
    all_bodies=sorted(remain.decompose(),key=lambda s:-s.volume())
    best=all_bodies[0]
    raw=as_mesh(best)
    losses=[]
    for k,p in ports():
        if k!=name:continue
        n=np.array(p['normal'])
        for h in p['holes']:
            die=pin(3.3,np.array(h),n,.01,3.49)
            losses.append((die^stock).volume()-(die^best).volume())
    print(name,'initial',round(stock.volume(),1),'lost',round(stock.volume()-best.volume(),1),'islands',[round(b.volume(),2) for b in all_bodies[1:6]], 'loss',round(max(losses),3),'ok',raw.is_volume,flush=True)
    if verbose:
      print('removed',[(round(l.volume(),2),np.round(l.bounding_box(),2)) for l in (stock^cut).decompose() if l.volume()>.5][:8])
    return best
def cutter2():
    M=np.array(read(FIT.parent/'compact_small/outputs/frame/placement.json')['joints']['head_yaw']['matrix'])
    def box(x1,x2,y1,y2,z1,z2):return md.Manifold.cube([x2-x1,y2-y1,z2-z1]).translate([x1,y1,z1])
    return box(-10.4,10.4,-18,20.5,-15.85,6.8).transform(M[:3].tolist())
