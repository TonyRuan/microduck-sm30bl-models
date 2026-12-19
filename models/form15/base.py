from pathlib import Path
import json,sys,numpy as np,os,xml.etree.ElementTree as ET
D=Path(__file__).resolve().parent
R=D.parent;A=R/'agile_hardware';F=R/'function_first';T=R/'fit_42/training'
sys.path[:0]=[str(D),str(D/'chin'),str(F),str(A),str(F/'support'),'/tmp/microduck-rl-env/lib/python3.12/site-packages']
import mujoco as mj
base=A/'model/full.xml'
read=lambda p:json.loads(Path(p).read_text())
def save(p,x):Path(p).write_text(json.dumps(x,indent=2,ensure_ascii=False,allow_nan=False,default=lambda v:v.tolist())+'\n')
def fmt(x):return ' '.join('%.13g'%v for v in x)
rows=read(A/'model/full.json')
orig={a['name']:a for a in rows}
side=['left','right']
sole_y=np.array([a[1]for a in read(T/'results/static_loads.json')['cop_mm']])*.001
def shift(k,d,x,b):
    for s,j in zip(side,[1,-1]):
        if k.startswith(s+'_ankle/') or k=='skin/'+s+'_foot':return np.array([x,-d*j,0.])
    if k.startswith(('head_pitch/','head_yaw/','head_roll/','mouth/','head_pitch_yaw','head_yaw_roll','head_carrier','skin/head_','skin/lower_bill','skin/face','guard')):return np.array([b,0.,0.])
    return np.zeros(3)
def group(body,d,x,b,real=None):
    loc=[];mass=[];inertia=[]
    for a in rows:
        if a['body']!=body:continue
        k=a['name'];name=k.replace('__','/');w=a['mass_g'];c=np.array(a['com_cad_mm']);u=np.array(a['unit_inertia_m2'])
        if real and k in real:
            v=real[k];c=np.array(v['com_mm']);u=np.array(v['I_m2']);w=v['mass_g']
        elif k.endswith('_shin'):
            c+=np.array([x,(-1 if k.startswith('left')else 1)*d,0])*.5
            if d or x:w+=2
        elif k in ('neck_front','neck_rear'):c[0]+=b/2
        else:c+=shift(name,d,x,b)
        loc.append(c*.001);mass.append(w*.001);inertia.append(u)
    w=np.array(mass);center=w@np.array(loc)/sum(w)
    I=sum(v*(L+np.eye(3)*(t@t)-np.outer(t,t))for v,t,L in zip(w,loc-center,inertia))
    return sum(w),center,I
def anchors(k):
    return np.array(read(T/'model/parameters.json')['joints'][k.removesuffix('_link')]['anchor_CAD_mm'])*.001
def moving(d,x,b,real=None):
    for k in ['neck_pitch_link','left_knee_link','right_knee_link']:
        w,c,I=group(k,d,x,b,real)
        yield k,w,c-anchors(k),I
def trim(m,d,offset=0):
    mj.mj_resetDataKeyframe(m,d,0);mj.mj_forward(m,d)
    com=d.subtree_com[1];ext=np.zeros(m.nv)
    y=d.site_xpos[[m.site(s+'_sole').id for s in side],1]+np.array([-1,1])*offset*.001
    l=(com[1]-y[1])/(y[0]-y[1])
    for s,t,y0 in zip(side,[l,1-l],y):
        mj.mj_applyFT(m,d,-m.opt.gravity*m.body_mass.sum()*t,np.zeros(3),np.array([com[0],y0,0.]),m.body(s+'_ankle_link').id,ext)
    hold=(d.qfrc_bias-d.qfrc_spring-ext)[6:]
    m.key_ctrl[0]=m.key_qpos[0,7:]+hold.round(5)/m.actuator_gainprm[:,0]
    return hold
def aligned_key(m,origin,n=0,hip=0,knee=0):
    q=origin.copy()
    q[12:14]+=np.deg2rad(n)
    j=np.deg2rad([hip,knee,knee-hip])
    q[9:12]+=j;q[19:22]-=j
    data=mj.MjData(m);data.qpos[:]=q;mj.mj_forward(m,data)
    q[2]-=data.site('left_sole').xpos[2]
    m.key_qpos[0,:]=q
def displaced(s,d,x,b):
    return shift(s,d,x,b)*.001
