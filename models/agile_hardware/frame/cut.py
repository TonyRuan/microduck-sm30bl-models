from core import *
from hashlib import sha256
def envelope(points,axis='xz'):
    p=np.asarray(points,float)
    if (p[:,0]@np.roll(p[:,1],-1))<(p[:,1]@np.roll(p[:,0],-1)):p=p[::-1]
    poly=md.CrossSection([p]).extrude(1000).translate([0,0,-500])
    return poly.rotate([90,0,0]) if axis=='xz' else poly

def box(lo,hi):
    return md.Manifold.cube(np.subtract(hi,lo)).translate(lo)
def trim(k):
    if k=='head_carrier':
        return [envelope([(-35.6,-21.6),(-6.8,-21.6),(7.6,1.5),(12.2,21),(29,37),(41.9,40),(41.9,62.5),(-7,62.5),(-44,41),(-44,3)],'xy'),
                envelope([(-44,320),(50,320),(50,355),(25,358),(9,361),(-7,359),(-30,351),(-44,347)])]
    if k=='head_yaw_roll':
        return [envelope([(-30.9,348),(-9,344),(5,339.5),(24,326),(73,326),(73,352),(77.5,366),(77.5,391.5),(54,391.5),(51.8,365),(48,352),(8,362),(-14,375),(-31,373)]),
                envelope([(-33,21),(-11,21),(22,18),(56,-9),(80,-9),(80,14),(67,23),(29,39),(-20,43),(-32,35)],'xy')-box([50,-20,337.9],[85,-2.2,368.4])-box([51,17,370],[80,35,401])-box([63,17.6,336],[79,25,356])]
    if k=='head_pitch_yaw':
        return [envelope([(11.2,368),(17.4,365),(17,353),(30,340),(33,317),(55.2,317),(55.2,341),(35,363),(34,391.6),(11.2,391.6)]),
                envelope([(11,-5),(28,-5),(34,-15),(55.2,-15),(55.2,12),(34,29),(11,25)],'xy')-box([8,-20,335],[31.75,0.8,348.5])-box([8,-20,347],[24,7.2,355])]
def build(k):
    old=solid(stock(k))
    s=old
    for part in trim(k):s=s^part
    parts=sorted(s.decompose(),key=lambda x:-x.volume())
    w=as_mesh(parts[0])
    print(k,old.volume(),w.volume,1-w.volume/old.volume(),'islands',np.round([p.volume() for p in parts[1:5]],2),flush=True)
    assert w.is_volume and len(w.split(only_watertight=False))==1
    cad=D/'cad'/f'{k}.stl';prt=D/'print'/f'{k}.stl'
    w.export(cad)
    v=w.copy()
    T=transform_for('frame',k)
    v.apply_transform(T);T[:3,3]-=v.bounds[0]
    v.apply_translation(-v.bounds[0])
    v.export(prt)
    w=tm.load_mesh(cad);v=tm.load_mesh(prt)
    for m in (v,w):assert m.is_volume and len(m.split(only_watertight=False))==1
    body=solid(w);outside=(body-old).volume()
    loss=[]
    for p in layout[k]['ports']:
        for h in p['holes']:
            land=pin(4.3,np.array(h),np.array(p['normal']),.01,3.49)
            loss.append((old^land).volume()-(body^land).volume())
    print('outside',outside,'land',np.round(loss,4))
    assert max(np.abs(loss))<.001 and abs(outside)<.1
    save(D/'checks'/f'{k}_geometry.json',dict(source_sha256=sha256((REV/f'{k}.stl').read_bytes()).hexdigest(),cad_sha256=sha256(cad.read_bytes()).hexdigest(),print_sha256=sha256(prt.read_bytes()).hexdigest(),stock_mm3=old.volume(),candidate_mm3=w.volume,offcuts_mm3=[p.volume() for p in parts[1:]],outside_mm3=outside,land_loss_mm3=loss,assembly_to_print=T.tolist(),volumetric_single_body=True))
if __name__=='__main__':
    for k in sys.argv[1:] or keys[1:]:build(k)
