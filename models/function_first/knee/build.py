"""Knee helper trials, all units mm, neutral assembly CAD frame."""
from pathlib import Path
import numpy as np,json,manifold3d as md,trimesh as tm
from scipy.spatial.transform import Rotation as R
D=Path(__file__).resolve().parent
G=D.parents[1]/'fit_42/training/cad_guard'
cfg=json.loads((G/'geometry.json').read_text()); cc=cfg['components'];jj=cfg['joints']
arr=np.load(G/'triangles.npz')
def read(i):return tm.Trimesh(arr[f'v{i}'],arr[f'f{i}'])
M=md.Manifold;C=md.CrossSection
def solid(m):
    s=M(md.Mesh(np.array(m.vertices,np.float32),np.array(m.faces,np.uint32)))
    assert s.status()==md.Error.NoError
    return s
def tri(s):
    assert s.status()==md.Error.NoError
    m=s.to_mesh()
    a=tm.Trimesh(m.vert_properties[:,:3],m.tri_verts)
    assert a.is_volume
    return a
O=np.array([-57.959832,110.647952]);A=O+[37,7.5];B=O+[-7,14]
def R2(q):
    t=np.radians(q)
    return np.array([[np.cos(t),-np.sin(t)],[np.sin(t),np.cos(t)]])
def pitch(q):return O+R2(q)@(B-O)
def tube(P,r):return C.circle(r,64).translate(P)
def ext(shape,a,b):
    return shape.extrude(b-a).transform([[1,0,0,0],[0,0,1,a],[0,1,0,0]])
def rod(P,r,a,b):return ext(tube(P,r),a,b)
def hollow(P,ro,ri,a,b):return ext(tube(P,ro)-tube(P,ri),a,b)
def hexagon(P,af):return C.circle(af/3**.5,6).translate(P)
def nut(P,y):return ext(hexagon(P,5.5)-tube(P,1.51),y,y+2.4)
def conic(P,r0,r1,a,b):
    return M.cylinder(b-a,r0,r1,64).transform([[1,0,0,P[0]],[0,0,1,a],[0,1,0,P[1]]])
def belt(q,full=False):
    V=pitch(q)
    hull=lambda r:(tube(A,r)+tube(V,r)).hull()
    return ext(hull(4.20) if full else hull(4.)-hull(2.5),137.1 if full else 137.85,143.1 if full else 142.35)
def printables():
    cheek=ext((tube(O,7.4)+tube(B,5.1)).hull()-hexagon(O,5.8)-tube(B,1.70),129.60,134.10)
    cheek-=conic(B,3.15,1.7,129.60,131.05)
    return dict(thigh=solid(read(228))-rod(A,1.70,121,131),arm=cheek,collar=hollow(O,4.70,3.40,124.40,129.60),
                post_A=hollow(A,4.50,1.70,128.60,136.60),post_B=hollow(B,4.50,1.70,134.10,136.60))
def hardware():
    h=dict()
    for k,p,y in [('A',A,128.6),('B',B,129.6)]:
        h[k+'_lower_washer']=hollow(p,4.5,1.6,136.6,137.1)
        h[k+'_upper_washer']=hollow(p,4.5,1.6,143.1,143.6)
        h[k+'_sleeve']=hollow(p,2.5,1.6,137.1,143.1)
        h[k+'_nut']=nut(p,143.6)
        if k=='A':h['A_screw']=rod(A,2.85,123.95,125.6)+rod(A,1.5,125.6,147.6)
        else:h['B_screw']=conic(B,2.95,1.5,129.6,131.05)+rod(B,1.5,131.05,147.6)
    h['axis_hex']=ext(hexagon(O,5.5)-tube(O,1.505),121.91,133.91)
    h['axis_washer']=hollow(O,4.5,1.6,134.1,134.6)
    h['axis_outer_screw']=rod(O,1.5,128.6,134.6)+rod(O,2.85,134.6,136.25)
    h['axis_inner_shank']=rod(O,1.49,111.25,127.25)
    return h
def main():
    for d in ('cad','print','reference'): (D/d).mkdir(exist_ok=True)
    mass={}
    shapes=printables();metal=hardware()
    for k,s in {**shapes,**metal,'belt':belt(0)}.items():
        m=tri(s)
        assert m.body_count==1
        orig=read(228).volume if k=='thigh' else 0.
        w=(m.volume-orig)*.001*(7.85 if k in metal else 1.27 if k!='belt' else 1.15)
        mass[k]=w
        for side in ['left','right']:
            v=m.copy()
            if side=='right':
                if k=='thigh':v=tri(solid(read(229))-rod(A,1.70,-131,-121))
                else:v.apply_scale([1,-1,1])
            p=D/('cad' if k in shapes else 'reference')/(side+'_'+k+'.stl')
            v.export(p);a=tm.load_mesh(p);assert a.is_volume and a.body_count==1
            if k in shapes:
                v.apply_transform([[1,0,0,0],[0,0,1,0],[0,-1 if side=='left' else 1,0,0],[0,0,0,1]])
                v.apply_translation(-v.bounds[0]);p=D/'print'/p.name;v.export(p)
                assert tm.load_mesh(p).is_volume
    mass['old_shank_and_nut']=-.00785*(np.pi*1.49**2*14+(5.5**2*np.sqrt(3)/2-np.pi*1.5**2)*2.4)
    print('grams',mass,sum(mass.values()))
    (D/'mass_delta_g.json').write_text(json.dumps(mass,indent=2)+'\n')
if __name__=='__main__':main()
