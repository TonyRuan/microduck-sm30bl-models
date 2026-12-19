"""Check insertion and fastening paths using the actual released joint meshes."""
from pathlib import Path
import json, math, os
import numpy as np
import trimesh as tm
import fcl
import manifold3d as mf
from scipy.spatial.transform import Rotation
HERE=Path(__file__).resolve().parent
SOURCE=HERE.parents[1]/'compact_small/outputs/joint'
ANGLE=84
def get(name):return tm.load_mesh(SOURCE/(name+'.stl'))
def part(name):return get('parts/'+name)
def obj(mesh):
    b=fcl.BVHModel();b.beginModel(len(mesh.vertices),len(mesh.faces))
    b.addSubModel(np.asarray(mesh.vertices,dtype='float64'),np.asarray(mesh.faces,dtype='int32'));b.endModel()
    return fcl.CollisionObject(b)

def cylinder(x,y,zmin,zmax,r):
    return tm.creation.cylinder(radius=r,height=zmax-zmin,sections=96).apply_translation([x,y,(zmin+zmax)/2])
def transform(o,deg=0,dx=0,dy=0,dz=0):
    o.setTransform(fcl.Transform(Rotation.from_euler('z',deg,degrees=True).as_matrix(),np.array([dx,dy,dz])))
def dist(a,b):
    d=fcl.distance(a,b,fcl.DistanceRequest(),fcl.DistanceResult())
    return max(0.,float(d))
def overlap(a,b):
    def make(t):
        return mf.Manifold(mf.Mesh(np.array(t.vertices,np.float32),np.array(t.faces,np.uint32)))
    aa=make(a);bb=make(b)
    assert aa.status()==bb.status()==mf.Error.NoError
    return (aa^bb).volume()
def sweep(a,b,vals,fn,step,scale=1):
    dd=[]
    for x in vals:
        fn(x)
        dd.append(dist(a,b))
    i=int(np.argmin(dd));lo=min(dd);bound=lo-step*scale/2
    return dict(tested=len(vals),min_gap_mm=round(lo,5),minimum_at=float(vals[i]),lower_bound_mm=round(bound,5))
def review():
    f01=part("F01_fixed_saddle");f02=part('F02_moving_fork');f04=part('F04_bearing_cover')
    revised=tm.load_mesh(HERE/'parts/F02_moving_fork.stl')
    motor=part('REF_SM30BL_case');worker=part('REF_SM30BL_shaft')
    cor=get('fixed_hardware').split();turn=get('moving_hardware').split()
    assert len(turn)==9 and len(cor)==20
    outer=[it for it in turn if it.centroid[1]>18]
    bolt=[it for it in turn if it.centroid[1]<1 and it.centroid[2]<0]
    plugs=get('rear_plugs');fixture=tm.util.concatenate((f01,f04,get('fixed_hardware')))
    rotor=tm.util.concatenate([revised]+outer);mov=obj(rotor);mot=obj(tm.util.concatenate([motor,worker]))
    raw=obj(f02);report={}
    old=[overlap(f02.copy().apply_transform(tm.transformations.rotation_matrix(math.radians(angle),[0,0,1])),motor.copy().apply_translation((0,0,11.))) for angle in (0,60,84,86)]
    report["original_overlap_at_11mm_mm3"]=dict(zip((0,60,84,86),old))
    sweep_angles=np.linspace(-86,86,689)
    transform(mot,dz=11.)
    rejections=[]
    for deg in sweep_angles:
        transform(raw,deg=deg)
        rejections.append(dist(raw,mot)==0)
    report['old_blocked_angles_0_25deg']=sum(rejections)
    report['old_tested_angles']=len(sweep_angles)
    for sense in (1,-1):
        degree=sense*ANGLE
        transform(mov,deg=degree);item={}
        item['servo_insertion']=sweep(mot,mov,np.linspace(0,60,601),lambda z:transform(mot,dz=z),.1)
        # Fastener paths before short-side fork closes. The installed ear shaft
        # axis must be clear below the saddle and above the nut seat.
        below=obj(tm.util.concatenate([cylinder(x,y,-50,24.8,3.15) for x in (-4.9,4.9) for y in (-34.2,14.2)]))
        upper=obj(tm.util.concatenate([cylinder(x,y,32.85,68,3.4) for x in (-4.9,4.9) for y in (-34.2,14.2)]))
        item['below_M3_head_driver_vs_fork_mm']=dist(below,mov)
        item['above_D6_8_nut_vs_fork_mm']=dist(upper,mov)
        item['above_D6_8_nut_vs_motor_mm']=dist(upper,obj(motor))
        item['below_M3_path_vs_saddle_except_entry_mm']=dist(below,obj(f01))
        item['below_M3_path_vs_other_hardware_mm']=dist(below,obj(tm.util.concatenate([f04]+bolt)))
        transform(mot)
        # Bridge and captive nuts with all ear and port nuts pre-loaded.
        step=.1
        rad=np.max(np.linalg.norm(rotor.vertices[:,:2],axis=1))
        for name,component in [('F01',f01),('F04',f04),('fixed_fasteners',get("fixed_hardware")),('casing',motor),('plugs',plugs)]:
            item['rotation_to_neutral_against_'+name]=sweep(mov,obj(component),np.linspace(0,degree,841),lambda deg:transform(mov,deg=deg),step,rad*math.pi/180)
        report['fork_start_deg_'+str(degree)]=item
    report['port_nuts_count_F02']=len(outer)
    report['port_nuts_count_F01']=int(sum(abs(it.centroid[0])>14. for it in cor))
    report['nominal_head_gaps']={'fork_screw_to_case':dist(obj(tm.util.concatenate(bolt)),obj(motor)),'F04_to_fork':dist(obj(f04),obj(revised))}
    connector=obj(plugs)
    # Insertion of the specified rigid plug placeholder from its open side.
    fixtures=obj(tm.util.concatenate([f01,f04,revised,*outer,*bolt,get('fixed_hardware')]))
    report['plug_insertion']=sweep(connector,fixtures,np.linspace(-40,0,161),lambda z:transform(connector,dz=z),.25)
    report['motor_vs_saddle_side_nuts']=dist(obj(motor),obj(tm.util.concatenate([it for it in cor if abs(it.centroid[0])>14.])))
    return report
if __name__=='__main__':
    data=review()
    (HERE/'path_checks.json').write_text(json.dumps(data,indent=2)+'\n')
    print(json.dumps(data,indent=2))
