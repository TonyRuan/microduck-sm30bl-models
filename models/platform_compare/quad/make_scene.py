"""Regenerate the compact 12-DoF SM30BL exploratory MuJoCo model."""
from pathlib import Path
import xml.etree.ElementTree as E
import json,shutil
import mujoco as mj
import numpy as np
D=Path(__file__).resolve().parent
source=D.parents[1]/'fit_42/training/model'
joint_parts=('F01_fixed_saddle','F02_moving_fork','F03_drive_cheek','F04_bearing_cover','REF_5x3p2x8_sleeve','REF_MR105ZZ','REF_SM30BL_case','REF_SM30BL_horn','REF_SM30BL_shaft')
colors={'frame':'.105 .252 .267 1','orange':'1 .5 .035 1','dark':'.08 .115 .14 1','white':'.91 .937 .90 1','metal':'.60 .665 .68 1','pad':'.038 .052 .065 1'}
part_colors=('frame','white','orange','metal','metal','metal','dark','metal','metal')
moving=(1,2,4,7,8)
L=.092
dx=0.066
dy=.024
dz=0.02
A=.47
pos0=[0.,0.,L*2*np.cos(A)+.014]
def fmt(a):return ' '.join('%.10g'%x for x in np.ravel(a))
def node(parent,tag,**kw):
    return E.SubElement(parent,tag,{(k[:-1] if k.endswith('_') else k):v if isinstance(v,str) else fmt(v) for k,v in kw.items()})
def part(link,kind,pos,size,mass,color,name=None,**kw):
    geom=node(link,'geom',type=kind,pos=pos,size=size,mass=mass,material=color,**kw)
    if name:geom.set('name',name)
    return geom
def box(link,pos,size,mass,color,**kw):
    return part(link,'box',pos,np.array(size)/2,mass,color,**kw)
def vec(x,y,z): return np.array([x,y,z],float)
# Values derived directly from joint hardware rows, including bearing, lead and screws.
def masses(ref):
    table=json.loads((source/'mass_table.json').read_text())
    rows=[r for r in table if r['name'].startswith(ref+'__')]
    move=sum(r['mass_g'] for r in rows if r['key'] in [joint_parts[i] for i in moving] or r['name'].endswith('fasteners_moving'))
    return [(sum(r['mass_g'] for r in rows)-move)/1000,move/1000]
heavy=masses('left_hip_yaw');regular=masses('left_hip_pitch')
def module(where,center,axis,s,move,weight,label):
    # Local shaft coordinate z runs from -15.4 through 46.9 mm.
    # Fork bridge on positive local Y points along the output linkage.
    Z=vec(s,0,0) if axis==0 else vec(0,s,0)
    Y=vec(0,0,1 if axis==0 else -1);X=np.cross(Y,Z)
    center=np.array(center)
    for i,n in enumerate(joint_parts):
        if bool(i in moving)!=move: continue
        node(where,'geom',type='mesh',pos=center-Z*.01575,xyaxes=[X,Y],mesh=n,material=part_colors[i],class_='detail',name=label+'_'+n)
    # Include estimated inertia and contact volumes. Decorative STL density is zero.
    dims=(.057,.026,.043) if axis==0 else (.026,.057,.043)
    if move:
        dims=(.059,.020,.009) if axis==0 else (.020,.059,.009)
    box(where,center+Y*(.016 if move else -.010),dims,weight,'frame',class_='collision',name=label+('_fork' if move else '_case'))
def add_joint(parent,pre,jname,xyz,axis,lohi):
    name=pre+'_'+jname
    b=node(parent,'body',name=name+'_link',pos=xyz)
    node(b,'joint',name=name,axis=axis,range=lohi)
    node(act,'position',name=name,joint=name,kp=12,kv=.22,forcerange=[-.980665,.980665],ctrlrange=[lohi[0]-.980665/12,lohi[1]+.980665/12])
    return b
root=E.Element('mujoco',model='SM30BL_12_quadruped')
node(root,'compiler',angle='radian',meshdir='assets',autolimits='true',inertiafromgeom='true')
node(root,'option',timestep=.001,integrator='implicitfast',gravity=[0,0,-9.80665],cone='elliptic',iterations=35)
node(root,'statistic',center=[0,0,.105],extent=.47)
base=node(root,'default')
node(base,'joint',damping=.026,armature=.00032,frictionloss=.004,solreflimit='.008 1')
node(base,'geom',contype=2,conaffinity=1,condim=4,friction='.75 .0015 .0001',solref='.012 1',solimp='.90 .97 .001',group=2)
node(node(base,'default',class_='collision'),'geom',group=3,rgba='0 0 0 0')
node(node(base,'default',class_='detail'),'geom',density=0,contype=0,conaffinity=0,group=2)
asset=node(root,'asset')
for n in joint_parts:
    (D/'assets').mkdir(exist_ok=True)
    shutil.copy2(source/'assets'/(n+'.stl'),D/'assets'/(n+'.stl'))
    node(asset,'mesh',name=n,file=n+'.stl',scale='.001 .001 .001',maxhullvert=96)
for n,c in colors.items():node(asset,'material',name=n,rgba=c,specular=.23,shininess=.28)
node(asset,'texture',type='2d',name='tiles',builtin='checker',rgb1='.23 .29 .30',rgb2='.35 .40 .38',width=256,height=256)
node(asset,'material',name='floor_mat',texture='tiles',texrepeat='8 8',texuniform='true',reflectance=.05)
world=node(root,'worldbody')
node(world,'geom',name='ground',type='plane',size='0 0 .02',material='floor_mat',contype=1,conaffinity=2,group=0,solref='.008 1',solimp='.92 .98 .001')
node(world,'light',pos='.45 -.65 1.6',dir='-.25 .30 -1',diffuse='.9 .9 .9')
node(world,'light',pos='-.4 .6 .8',dir='.2 -.4 -.8',diffuse='.45 .45 .45',castshadow='false')
node(world,'camera',name='overview',mode='targetbody',target='torso',pos='.48 -.56 .32',fovy=38)
torso=node(world,'body',name='torso',pos=pos0)
node(torso,'freejoint',name='root')
node(torso,'site',name='imu',pos='0 0 0',size='.001',rgba='0 0 0 0')
act=node(root,'actuator')
# Chassis, electronic pack and mounting stays.
box(torso,[0,0,-.020],[.208,.100,.004],.057,'frame',name='belly')
box(torso,[0,0,.024],[.208,.100,.004],.057,'white',name='deck')
box(torso,[0,0,.002],[.130,.076,.038],.250,'dark',name='electronics_allowance')
for x in (-0.088, 0.088):
    box(torso,[x,0,.002],[.024,.098,.040],.020,'frame')
    for s in (-1,1):
        box(torso,[x,s*.052,-.016+dz/2],[.031,.013,.028],.008,'orange')
# Paint the forward lip for heading.
box(torso,[.094,0,.0265],[.020,.098,.001],0,'orange',class_='detail')
for y in (-.025,.025):
    box(torso,[.101,y,.007],[.003,.023,.009],0,'white',class_='detail')
for front,side,n in [(1,1,'FL'),(1,-1,'FR'),(-1,1,'RL'),(-1,-1,'RR')]:
    p=vec(front*0.088,side*.073,dz)
    module(torso,p,0,front,False,heavy[0],n+'_roll')
    roll=add_joint(torso,n,'roll',p,[1,0,0],[-.42,.42])
    module(roll,[0,0,0],0,front,True,heavy[1],n+'_roll')
    # Roll output towards hip case. Layout reserves 14 mm between the two case envelopes.
    box(roll,[front*0.024000,side*.006,.027],[0.050000,.022,.006],0.010000,'white')
    box(roll,[front*(dx-.022),side*.018,.018-dz/2],[.007,.028,.024+dz],.008+dz*.225,'white')
    b=vec(front*dx,side*dy,-dz)
    module(roll,b,1,side,False,regular[0],n+'_pitch')
    thigh=add_joint(roll,n,'pitch',b,[0,1,0],[-.32,.90])
    module(thigh,[0,0,0],1,side,True,regular[1],n+'_pitch')
    box(thigh,[0,0,-.039],[.020,.023,.031],.013,'frame')
    for s in (-1,1):
        box(thigh,[s*.017,side*.012,-.052],[.005,.015,.045],.005,'white')
    knee=vec(0,0,-L)
    module(thigh,knee,1,side,False,regular[0],n+'_knee')
    shin=add_joint(thigh,n,'knee',knee,[0,1,0],[-1.62,-.24])
    module(shin,[0,0,0],1,side,True,regular[1],n+'_knee')
    box(shin,[0,0,-.030],[.021,.026,.012],.005,'orange')
    part(shin,'capsule',[0,0,-.058],[.009,.026],.016,'frame')
    part(shin,'sphere',[0,0,-L],[.014],.012,'pad',name=n+'_sole_pad',priority=1,solref='.002 1',solimp='.97 .995 .001')
    node(shin,'site',name=n+'_sole',pos=[0,0,-L],type='sphere',size='.001',rgba='0 0 0 0')
sensors=node(root,'sensor')
for tag in ('framequat','gyro','accelerometer'):
    if tag=='framequat':node(sensors,tag,name='imu_quat',objtype='site',objname='imu')
    else:node(sensors,tag,name='imu_'+tag,site='imu')
k=node(node(root,'keyframe'),'key',name='stand',qpos=pos0+[1,0,0,0]+[0,A,-2*A]*4,ctrl=[0,A,-2*A]*4)
E.indent(root)
def write():
    E.ElementTree(root).write(D/'scene.xml',encoding='utf-8',xml_declaration=True)
    return mj.MjModel.from_xml_path(str(D/'scene.xml'))
m=write();d=mj.MjData(m);mj.mj_resetDataKeyframe(m,d,0);mj.mj_forward(m,d)
F=np.zeros(m.nv)
for leg in ['FL','FR','RL','RR']:
    site=d.site(leg+'_sole').xpos
    react=m.body_mass.sum()*9.80665*.25*(1+d.subtree_com[1,0]/site[0])
    mj.mj_applyFT(m,d,[0.,0.,react],np.zeros(3),site,m.body(leg+'_knee_link').id,F)
pre=(d.qfrc_bias-F)[6:]/12
k.set('ctrl',fmt(d.qpos[7:]+pre));m=write()
print('total',m.body_mass.sum(),'body',m.body_mass,'com',d.subtree_com[1],'support Nm',pre*12)
