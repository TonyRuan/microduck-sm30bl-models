"""Home FDM SM30BL fork. All dimensions mm. +Z shaft; +Y short servo ear."""
from pathlib import Path
import json
import sys
import cadquery as cq
import numpy as np
import trimesh

ROOT=Path(__file__).resolve().parents[2]
OUT=ROOT/'compact_small/outputs/joint'
sys.path.insert(0,str(ROOT/'work/servo'))
from build_reference import servo_body,installed_horn

def box(x0,x1,y0,y1,z0,z1):
    return cq.Solid.makeBox(x1-x0,y1-y0,z1-z0,(x0,y0,z0))

def cyl(r,x,y,z,l,d=(0,0,1)):
    return cq.Solid.makeCylinder(r,l,(x,y,z),d)

def dz(r,z0,z1,x=0,y=0):
    return cyl(r,x,y,z0,z1-z0)

def rcone(r1,r2,p,l,d=(0,0,1)):
    return cq.Solid.makeCone(r1,r2,l,p,d)

def hexprism(af,length,point,direction=(0,0,1)):
    # Specify across FLATS so the printed cavity correctly fits a real hex nut.
    plane=cq.Plane(origin=point,normal=direction)
    return cq.Workplane(plane).polygon(6,af/np.cos(np.pi/6)).extrude(length).val()

def fixed_saddle():
    # Thickened side walls form nut pockets. The carrier stays clear of both
    # rear plugs, and only crosses the rear cover on the shaft-center line.
    stock=[box(-19.5,19.5,-38.2,-30.65,24.85,29.05),
           box(-19.5,19.5,10.65,17.8,24.85,29.05),
           box(-19.5,19.5,-4.7,4.7,-7.15,-2.0),
           dz(7.9,-7.15,-2.0)]
    for s in (-1,1):
        lo,hi=sorted((s*14.5,s*19.5))
        stock += [box(lo,hi,-38.2,17.8,24.85,29.05),
                  box(lo,hi,-21,1.0,6.1,29.05),
                  box(lo,hi,-4.7,4.7,-7.15,29.05)]
    shape=stock[0].fuse(*stock[1:])
    allow=box(-20,20,-39,.1,-8,31).fuse(dz(20.45,-8,31))
    shape=shape.intersect(allow)
    # Clear the two upper M3 output-port nuts as their corners pass here.
    trim=box(-20,20,0,20,24.1,26.55).cut(dz(19.30,24.0,26.65))
    cut_post=box(-20,20,0,20,-8,24.20).cut(dz(19.55,-8.1,24.30))
    shape=shape.cut(trim,cut_post)
    cuts=[dz(5.075,-7.3,-2.95),dz(4.15,-3.0,-1.9)]
    for x in (-9.35,9.35):
        # M2 nut pushed down from the motor side; the steel nut takes the thread.
        cuts.extend([dz(1.12,-7.3,-1.9,x),hexprism(4.25,2.25,(x,0,-4.10))])
    for x in (-4.9,4.9):
        for y in (-34.2,14.2):
            cuts.extend([dz(1.7,24.7,29.25,x,y),rcone(3.15,1.7,(x,y,24.85),1.45)])
    for y in (-16,-4):
        for z in (11,23):
            cuts.append(cyl(1.7,-20,y,z,40,(1,0,0)))
            for s in (-1,1):
                cuts.append(hexprism(5.8,3.1,(s*14.4,y,z),(s,0,0)))
    return shape.cut(*cuts).clean()

def clevis():
    # The hub and the driving leg have real section, and are captured by nuts;
    # neither M3 tapped plastic nor the screw shank serves as the idler bearing.
    stock=[dz(7.8,-15.4,-9.25),box(-7.8,7.8,0,24,-15.4,-9.25),
           box(-10.0,10.0,19,24,-15.4,28),
           box(-12.9,12.9,19,24,24,28),
           box(-12.9,12.9,19,24,36.4,40),
           box(-10,10,19,24,36.4,46.9),
           box(-10,10,14.0,24,39.1,46.9)]
    for s in (-1,1):
        a,b=sorted((s*8.5,s*12.9))
        stock.append(box(a,b,19,24,27.7,36.75))
    shape=stock[0].fuse(*stock[1:])
    # Radially scallop the inward face of the moving bridge around the four
    # servo ear nuts, while retaining 3.2mm or more of wall at the centerline.
    cuts=[dz(20.8,24.1,37.8),box(-15,15,18.9,19.99,-9.24,24.10),
          box(-15,15,18.9,19.99,37.8,39.11),dz(1.7,-15.6,-9.1),
          dz(2.56,-10.75,-9.1),hexprism(5.8,2.64,(0,0,-15.55))]
    for x in (-5,5):
        for z in (11,23):
            cuts += [cyl(1.7,x,18.8,z,5.5,(0,1,0)),
                     hexprism(5.8,3.2,(x,18.8,z),(0,1,0))]
        # Source: RX-M3 x5.7; 4.6 OD & 4.0 vendor pilot, 6.8 depth.
        cuts.append(dz(2.0,40.1,47.1,x,19))
    return shape.cut(*cuts).clean()

def drive_cheek():
    stock=dz(12.15,46.9,50.4).fuse(box(-9.0,9,0,24,46.9,50.4),
                                    box(-10,10,14,24,46.9,51.2))
    cuts=[dz(3.55,46.8,51.3)]
    for x,y in [(8.25,0),(-8.25,0),(0,8.25),(0,-8.25)]:
        cuts.extend([dz(1.7,46.8,50.5,x,y),rcone(3.15,1.7,(x,y,50.4),1.45,(0,0,-1))])
    for x in (-5,5):
        cuts.extend([dz(1.7,46.8,51.4,x,19),rcone(3.15,1.7,(x,19,51.2),1.45,(0,0,-1))])
    return stock.cut(*cuts).clean()

def bearing_cover():
    obj=dz(7.3,-8.85,-7.15).fuse(box(-12.4,12.4,-3.6,3.6,-8.85,-7.15))
    cuts=[dz(4.15,-9,-7)]
    for x in (-9.35,9.35):
        cuts.extend([dz(1.12,-9,-7,x),rcone(2.15,1.12,(x,0,-8.85),1.03)])
    return obj.cut(*cuts).clean()

def spacer():
    # Catalogue nominal 5.0mm OD, shop select sliding-fit OD 4.97..5.00.
    # CAD uses midpoint 4.985. The stock sleeve is 8mm long, bore 3.2 mm.
    return dz(2.4925,-10.75,-2.75).cut(dz(1.6,-10.9,-2.6))

def bearing():
    return dz(5,-6.95,-2.95).cut(dz(2.5,-7,-2.9))

def case():
    return servo_body().cut(box(-15,15,-38,18,40.1,49)).clean()

def shaft():
    return servo_body().intersect(box(-15,15,-38,18,40.1,49)).clean()

def fixed_hardware():
    parts=[]
    for x in (-4.9,4.9):
        for y in (-34.2,14.2):
            parts += [hexprism(5.5,2.4,(x,y,32.85)),dz(1.49,35.25,36.85,x,y)]
    for x in (-9.35,9.35):
        parts += [hexprism(4,1.6,(x,0,-4.10)),dz(.98,-2.50,-.85,x)]
    # Captive side nuts sit inside their recessed pockets. Include their real
    # hole so an external fastener can be represented consistently if needed.
    for s in (-1,1):
        for y in (-16,-4):
            for z in (11,23):
                nut=hexprism(5.5,2.4,(s*15.1,y,z),(s,0,0))
                parts.append(nut.cut(cyl(1.51,s*15,y,z,2.7,(s,0,0))))
    return cq.Compound.makeCompound(parts)

def moving_hardware():
    # M3x14 button head faces the case; washer retains the journal sleeve only.
    # The front surface of the bearing has 0.20mm axial clearance to washer.
    parts=[dz(2.85,-2.25,-.60),dz(3.00,-2.75,-2.25).cut(dz(1.6,-3,-2)),
           dz(1.49,-16.25,-2.25),
           hexprism(5.5,2.4,(0,0,-15.31)).cut(dz(1.51,-15.5,-12.8)),
           dz(2.85,46.9,48.55)]
    for x in (-5,5):
        for z in (11,23):
            nut=hexprism(5.5,2.4,(x,19.6,z),(0,1,0))
            parts.append(nut.cut(cyl(1.51,x,19.5,z,2.7,(0,1,0))))
    return cq.Compound.makeCompound(parts)

def rear_plugs():
    return cq.Compound.makeCompound([box(x-3.5,x+3.5,-24.55,-10.55,-16,0) for x in (-10,10)])

PARTS={
    'F01_fixed_saddle':(fixed_saddle,'fixed','PETG or PA','FDM',(.15,.46,.49)),
    'F02_moving_fork':(clevis,'moving','PETG or PA','FDM',(.80,.50,.17)),
    'F03_drive_cheek':(drive_cheek,'moving','PETG or PA','FDM',(.89,.62,.24)),
    'F04_bearing_cover':(bearing_cover,'fixed','PETG or PA','FDM',(.45,.58,.59)),
    'REF_5x3p2x8_sleeve':(spacer,'moving','metal','purchased journal + M3 retaining screw',(.65,.69,.71)),
    'REF_MR105ZZ':(bearing,'fixed','steel','purchased 5x10x4',(.36,.40,.43)),
    'REF_SM30BL_case':(case,'fixed','servo','purchased + reference envelope',(.15,.17,.18)),
    'REF_SM30BL_shaft':(shaft,'moving','servo','internal to purchased servo',(.31,.34,.36)),
    'REF_SM30BL_horn':(installed_horn,'moving','aluminium','purchased 4xM3 horn',(.68,.74,.75)),
}

def main():
    pdir=OUT/'parts';pdir.mkdir(exist_ok=True,parents=True)
    assembly=cq.Assembly(name='compact_SM30BL_home_FDM')
    info={}
    shapes={}
    for name,(fn,group,mat,process,col) in PARTS.items():
        s=fn();assert s.isValid() and len(s.Solids())==1,name
        file=str(pdir/name)
        cq.exporters.export(s,file+'.step')
        cq.exporters.export(s,file+'.stl',tolerance=.025,angularTolerance=.11)
        assert trimesh.load_mesh(file+'.stl').is_volume,name
        assembly.add(s,name=name,color=cq.Color(*col))
        info[name]=dict(group=group,material=mat,process=process,color=col,
                        volume_mm3=round(s.Volume(),3),mesh=f'parts/{name}.stl',
                        centroid_mm=list(s.Center().toTuple()))
        shapes[name]=s
    for group in ('fixed','moving'):
        s=cq.Compound.makeCompound([shapes[k] for k,rec in info.items() if rec['group']==group])
        cq.exporters.export(s,str(OUT/f'{group}.stl'),tolerance=.025,angularTolerance=.11)
    for k,fn in [('rear_plugs',rear_plugs),('fixed_hardware',fixed_hardware),('moving_hardware',moving_hardware)]:
        cq.exporters.export(fn(),str(OUT/(k+'.stl')),tolerance=.035,angularTolerance=.11)
    assembly.export(str(OUT/'compact_joint.step'))
    data=dict(units='mm',joint_axis=[0,0,1],joint_axis_point=[0,0,20],parts=info,
        fixed_ports=[dict(plane_x=s*19.5,normal=[s,0,0],center=[s*19.5,-10,17],
          holes=[[s*19.5,y,z] for y in (-16,-4) for z in (11,23)]) for s in (-1,1)],
        moving_port=dict(plane_y=24.,normal=[0,1,0],center=[0,24.,17],
          holes=[[x,24.,z] for x in (-5,5) for z in (11,23)]),
        external_mount='M3x8 button head through 3.5mm nominal link cheek into M3 hex nut captive in printed pocket.',
        grouped_positive_geometry=['fixed.stl','moving.stl','fixed_hardware.stl','moving_hardware.stl'],
        accessories=['rear_plugs.stl'])
    (OUT/'joint_parts.json').write_text(json.dumps(data,indent=2)+'\n')

if __name__=='__main__': main()
