"""Check whether OEM material can be reinstated near non-grille openings.
This is a diagnostic counterfactual, not geometry for installation."""
from pathlib import Path
import sys
D=Path(__file__).resolve().parent
P=D.parents[1]
sys.path.insert(0,str(P.parent/'compact_small/skin'))
from common import *
H=P/'alltop/P6G_Sim/P6'
sys.path.insert(0,str(H/'geom'))
from cadcheck import Guard,make,fcl
from scipy.spatial.transform import Rotation
def probe(g,o):
    m=tri(o);obj=make(m.vertices,m.faces)
    def transform(j,a):
        R=Rotation.from_rotvec(g.axes[j]*np.deg2rad(a)).as_matrix()
        return fcl.Transform(R,g.anchors[j]-R@g.anchors[j])
    hits={}
    for i,(name,j,v,f)in enumerate(g.raw):
        if name in ('head_L','head_R')or j not in(7,8,9,10):continue
        O=g.objects[i]
        for q in {7:[(y,r) for y in [0.,-10.,8.] for r in [0.,-8.,11.]],8:[0.,-8.,11.],(9):[0.],(10):[0.,15.,30.]}[j]:
            if j==7:
                a=np.zeros(15);a[7:9]=np.deg2rad(q)
                U,t=g.fk(a);A=U[0,9].T@U[0,7];v=U[0,9].T@(t[0,7]-t[0,9])
                O.setTransform(fcl.Transform(A,v))
            else:O.setTransform(transform(8,-q) if j==8 else transform(9,q))
            if fcl.collide(obj,O,fcl.CollisionRequest(),fcl.CollisionResult()):
                hits.setdefault(name,[]).append(q)
    return hits
def run():
    g=Guard(H/'simulation/seat.xml')
    d={}
    original_top=world(src('top_head_shell'))
    for side in 'LR':
        sign=1 if side=='L'else -1
        old=manifold(trimesh.load(P/f'P6C/P6/simulation/assets/head_{side}.stl'))
        results={}
        for k,v in {'crown relief':([9,1,386],[62,30,430]),'ear relief':([10,40,348],[75,80,399]),'rear service':([-52,1,345],[-34,37,383])}.items():
            roi=box(*v).scale([1.,sign,1.])
            missing=(original_top^roi)-old
            assert missing.volume()>2
            results[k]=dict(original_excess_mm3=missing.volume(),bounds=missing.bounding_box(),intersections=probe(g,missing))
        d[side]=results
    print(d)
    (D/'openings.json').write_text(json.dumps(d,indent=2)+'\n')
if __name__=='__main__':run()
