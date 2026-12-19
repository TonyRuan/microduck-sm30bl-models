from cutter import *
from bolt_access import component
class Candidate(BooleanStation):
 def __init__(self):
    super().__init__()
    for i,key in enumerate(self.names):
        path=D/(key+'.stl')
        if path.is_file():
            m=trimesh.load_mesh(path)
            self.low[i],self.high[i]=m.bounds
            self.solids[i]=component(m.vertices,m.faces)
            self.cache[i]=solid(m)
def hits(st,g,B):
    box=g.bounding_box()
    for b in B[np.all(np.minimum(box[3:],st.high[B])-np.maximum(box[:3],st.low[B])>.00001,axis=1)]:
        v=g^st.body(b)
        if v.volume()>1e-6:yield st.names[b],v.volume(),v.bounding_box()
def note(peaks,pair,v,box,t):
 if v>peaks.get(pair,{}).get('mm3',1e-6):peaks[pair]=dict(mm3=v,box=box,t=t)
def straight(st,seq,d):
 A,B=membership(st,seq)
 d=np.array(d);d=d/np.linalg.norm(d);peaks={}
 for step in np.r_[0.,np.arange(.05,3.01,.05),np.arange(3.1,30.01,.1),np.arange(30.25,150.01,.25)]:
    if not clashes(st,A,B,d*step):continue
    for a in A:
        for key,v,box in hits(st,st.body(a).translate((d*step).tolist()),B):
            note(peaks,st.names[a]+' : '+key,v,box,step)
 print(seq,d,peaks,flush=True);return peaks
def swing(st,seq):
 A,B=membership(st,seq)
 s=1 if seq==18 else -1
 # Port heads belonging to the assembled moving link and the fixed saddle
 A=np.r_[A,[i for i,key in enumerate(st.names) if key.endswith('_port_heads') and key.split('/')[0] in ROUTES[seq]['moving']]].astype(int)
 pivot=np.array([4.86,s*18.,175.]);peaks={}
 for z in np.r_[np.arange(0.,10.,.05),np.arange(10.,20.,.1),np.arange(20.,61.,.25)]:
    R=Rotation.from_rotvec([np.deg2rad(s*min(z*2.5,11.)),0.,0.]).as_matrix()
    delta=np.array([0.,s*.12*min(z,4.4),-z])+pivot-R@pivot
    for a in A:
        g=st.body(a).transform(np.c_[R,delta].tolist())
        for key,v,box in hits(st,g,B):
            note(peaks,st.names[a]+' : '+key,v,box,z)
 print(seq,peaks,flush=True);return peaks
def yaw(st,seq):
 A,B=membership(st,seq);side=1 if seq==17 else -1
 shape=st.body(A[0]);name=st.names[A[0]]
 new=shape-solid(trimesh.load_mesh(STOCK/(name+'.stl')))
 peaks={};pos=np.array([4.858948,31.5*side,208.447952])
 Y=np.array([i for i,v in enumerate(st.names) if 'hip_yaw/F01' in v or v in ['trunk','skin/body_L','skin/body_R','rear_tray']])
 for a in np.arange(-23.,23.01,.5):
    R=Rotation.from_rotvec([0.,0.,np.deg2rad(a)]).as_matrix()
    g=new.transform(np.c_[R,pos-R@pos].tolist())
    for key,v,box in hits(st,g,Y):note(peaks,key,v,box,a)
 for key,v,box in hits(st,new,np.array([i for i in range(len(st.names)) if i!=A[0]])):note(peaks,key,v,box,0.)
 print(seq,'new',new.volume(),'neutral and yaw',peaks,flush=True);return peaks
def pads(st,seq):
 a=membership(st,seq)[0][0];name=st.names[a]
 old=solid(trimesh.load_mesh(STOCK/(name+'.stl')));change=old-st.body(a);peaks={}
 for rec,p in ports():
    if rec!=name:continue
    for i,h in enumerate(p['holes']):
        v=change^pin(3.35,np.array(h),np.array(p['normal']),.001,3.49)
        if v.volume()>1e-4:note(peaks,p['joint']+str(i),v.volume(),v.bounding_box(),0.)
 print(name,'seats',peaks,flush=True)
 return peaks
def run(st):
 res={}
 for seq in [17,26]:
    res[f'yaw_{seq}']=yaw(st,seq);res[f'seats_{seq}']=pads(st,seq)
 for seq in [17,26,30,31,34]:
    d=read(D/'solution.json')[str(seq)]['d'] if seq in [17,26] else ([-.75,-1.,1.] if seq==30 else ([-.75,1.,1.2] if seq==31 else ROUTES[seq]['route']))
    res[seq]=straight(st,seq,d)
 for seq in [18,27]:res[seq]=swing(st,seq)
 out('audit.json',res)
if __name__=='__main__':run(Candidate())
