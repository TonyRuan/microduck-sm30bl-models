"""Nominal free-body calculation for the moving head stem. mm, g, N, MPa."""
from pathlib import Path
import json,hashlib
import numpy as np
import trimesh as tm
import manifold3d as md
D=Path(__file__).resolve().parent
names=['pod_hood','pod_face','pod_bill','pod_hardware']
meshes={n:tm.load_mesh(D/'cad'/(n+'.stl')) for n in names}
def read(p):return json.loads(p.read_text())
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
layout=read(D/'layout.json')
mount=np.asarray(layout['mount'])
xc=layout['X']-3.5/2
yc,zc=mount.mean(axis=0)
g=9.81
mass={}
for k in names:
    mp=D/(k+'.json')
    if k=='pod_hardware':
        mass[k]=6*1.15
    else:
        info=read(mp)
        assert info['sha256']==sha(D/'print'/(k+'.stl'))
        mass[k]=info['mass']
def top_com(z):
    C=[];W=[]
    for k,m in meshes.items():
        region=m
        if z is not None and m.bounds[0,2]<z:
            s=md.Manifold(md.Mesh(np.asarray(m.vertices,np.float32),np.asarray(m.faces,np.uint32)))
            v=s.trim_by_plane((0,0,1),float(z)).to_mesh()
            region=tm.Trimesh(v.vert_properties[:,:3],v.tri_verts)
            assert region.is_volume
        W.append(region.volume/m.volume*mass[k]);C.append(region.center_mass)
    return sum(W),np.array(W)@C/sum(W)
mt,ct=top_com(None)
def geom(z,skins=False):
    s=meshes['pod_hood'].section([0,0,1],[0,0,z])
    assert s.is_closed
    widths=[]
    for p in s.discrete:
        x0,y0=p[:,:2].min(axis=0);x1,y1=p[:,:2].max(axis=0)
        assert abs(x0-(xc-1.75))<.0001 and abs(x1-(xc+1.75))<.0001
        widths.append([y0-yc,y1-yc])
    intervals=np.sort(np.asarray(widths),axis=0)
    np.testing.assert_allclose(intervals,-intervals[::-1,::-1],atol=.0001)
    width=np.diff(intervals).sum()
    # Plate thickness 3.50. Two 0.60 face skins in the sensitivity, with a bonded shear web.
    t=3.50; core=t-1.20 if skins else 0.
    area=width*(t-core)
    ix=(t-core)*np.diff(intervals**3).sum()/3
    iy=width*(t**3-core**3)/12
    return dict(z_mm=z,width_net_mm=width,width_gross_mm=intervals.max()-intervals.min(),
                A_mm2=area,Wx_mm3=ix/intervals.max(),Wy_mm3=iy/(t/2),intervals_rel_y_mm=intervals.tolist())
def forces():
    for n in [1,3]:
        for j,v in enumerate('XYZ'): yield str(n)+'g_'+v,n*np.eye(3)[j]
    yield '3g_X_plus_gravity',np.array([3.,0.,-1.])
    yield '3g_Y_plus_gravity',np.array([0.,3.,-1.])
    yield "3g_minusX_plus_gravity",np.array([-3.,0.,-1.])
    yield "3g_minusY_plus_gravity",np.array([0.,-3.,-1.])
def section(name,z,skins):
    a=geom(z,skins)
    cut=np.array([xc,yc,z])
    w,c=top_com(z)
    result={'geometry':a,'above_g':w,'above_com_mm':c.tolist(),'cases':{}}
    # Compare exact clipped uniform mesh to the full lump at CAD COM.
    # Individual cases retain the larger absolute stress estimate.
    for case,vector in forces():
        def stats(m,p,mode):
            f=m*.001*g*vector
            M=np.cross(p-cut,f)
            normal=abs(f[2])/a['A_mm2']+abs(M[0])/a['Wx_mm3']+abs(M[1])/a['Wy_mm3']
            return dict(force_N=f.tolist(),moment_Nmm=M.tolist(),model=mode,
                        nominal_normal_MPa=normal,avg_shear_MPa=np.linalg.norm(f[:2])/a['A_mm2'])
        r=stats(mt,ct,'all');u=stats(w,c,'above')
        result['cases'][case]=max((r,u),key=lambda q:q['nominal_normal_MPa'])
    coeff=np.array([result['cases']['1g_'+v]['nominal_normal_MPa'] for v in 'XYZ'])
    result['bound_for_any_direction_3g_MPa']=3*np.linalg.norm(coeff)
    return result
def bolts():
    yz=mount-[yc,zc]
    y,z=yz.T
    b=np.array([layout['X']-3.5,yc,zc])
    result={}
    for case,v in forces():
        f=mt*.001*g*v
        mx,my,mz=np.cross(ct-b,f)
        axial=f[0]/4+my*z/(z@z)-mz*y/(y@y)
        shear_y=f[1]/4-mx*z/(y@y+z@z)
        shear_z=f[2]/4+mx*y/(y@y+z@z)
        efforts=np.array([axial,shear_y,shear_z]).T
        np.testing.assert_allclose(efforts.sum(axis=0),f,atol=1e-8)
        np.testing.assert_allclose(np.cross(np.column_stack([np.zeros(4),yz]),efforts).sum(axis=0),[mx,my,mz],atol=1e-8)
        peak=np.max(abs(axial))
        shear=np.max(np.hypot(shear_y,shear_z))
        result[case]=dict(axial_peak_N=peak,shear_peak_N=shear,
                      avg_hole_bearing_MPa=shear/(3*3.5),avg_head_contact_MPa=peak/(np.pi*(2.85**2-1.7**2)))
    return result
result=dict(sha256={n:sha(D/'cad'/(n+'.stl')) for n in names},mass_g=mass,total_g=mt,com_mm=ct.tolist(),g_used=g,
          sections={},bolt_increment=bolts())
for label,z in [('free',237.20),('upper',mount[:,1].max()),('lower',mount[:,1].min())]:
    for skins in (False,True):
        name=label+('_skins' if skins else '')
        s=section(label,z,skins);result['sections'][name]=s
        print(name,'geom',*[round(s['geometry'][k],3) for k in ('width_gross_mm','width_net_mm','A_mm2','Wx_mm3','Wy_mm3')])
        print('nominal',*[round(q['nominal_normal_MPa'],5) for q in s['cases'].values()],'any',round(s['bound_for_any_direction_3g_MPa'],5))
print(mt,ct)
print(result['bolt_increment'])
(D/'bending.json').write_text(json.dumps(result,indent=2)+'\n')
