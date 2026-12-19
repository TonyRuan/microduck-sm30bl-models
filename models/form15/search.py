"""Fixed-reference forward dynamics with physical axes changed. Coarse screen, no assertion of fabrication."""
from base import *
import multiprocessing as mp,itertools,csv,time,functools
from walk_test import Feedback
leg=np.r_[0:5,10:15]
@functools.lru_cache(None)
def inert(d,x,b):
    p={}
    for k,w,c,I in moving(d,x,b):
        e,v=np.linalg.eigh(I);v[:,2]*=np.linalg.det(v)
        q=np.zeros(4);mj.mju_mat2Quat(q,v.flatten())
        p[k]=(w,c,e,q)
    return p
def start():
    global m,data,pos,geoms,key,lim
    m=mj.MjModel.from_xml_path(str(base));data=mj.MjData(m)
    pos=m.body_pos.copy();geoms=m.geom_pos.copy();key=m.key_qpos[0].copy()
    lim=np.deg2rad(np.array(list(read(F/'portable/limits.json').values())))
def setup(d,x,b,off,n=0,hip=0,knee=0):
    m.body_pos[:]=pos;m.geom_pos[:]=geoms
    for k,(w,c,e,q) in inert(d,x,b).items():
        z=m.body(k);z.mass[0]=w;z.ipos[:]=c;z.inertia[:]=e;z.iquat[:]=q
    for k,s in [('left_ankle','left_ankle/'),('right_ankle','right_ankle/'),('head_pitch','head_pitch/')]:
        v=displaced(s,d,x,b);m.body(k+'_link').pos[:]+=v;m.geom('case_'+k).pos[:]+=v
    mj.mj_setConst(m,data)
    aligned_key(m,key,n,hip,knee)
    return trim(m,data,off)
def sample(a):
    d,x,b,t,n,h,k=a
    hold=setup(*a)
    mj.mj_resetDataKeyframe(m,data,0);mj.mj_forward(m,data)
    L0=data.subtree_com[1].copy()
    tr=Feedback(m);tr.policy.reset(data)
    r=tr.policy
    count=260;hist=np.empty((count*20,15));q=np.empty_like(hist)
    fz=[];vel=[];error=0;z=0
    for j in range(count):
        data.ctrl[:]=r.act(data)
        for u in range(20):
            mj.mj_step(m,data);hist[z]=data.actuator_force;q[z]=data.qpos[7:];z+=1
        if data.subtree_com[1,2]<.16 or abs(data.xmat[1,3])>.65 or abs(data.xmat[1,7])>.50:break
    peak,mean=np.max(abs(hist[:z,leg]),axis=1),np.sqrt(np.mean(hist[:z]**2,axis=0))
    dx,dy,dz=data.subtree_com[1]-L0
    error=np.sum(((q[:z]<lim[:,0]) | (q[:z]>lim[:,1])).any(1))
    return dict(d=d,x=x,b=b,offset=t,n=n,hip=h,knee=k,s=z*.001,dx=dx,dy=dy,dz=dz,err_ms=int(error),sat_pct=np.mean(peak>.980664)*100,stand_leg=max(abs(hold[leg])),stand_neck=abs(hold[5]),leg_max_rms=max(mean[leg]),neck_rms=mean[5],knee_rms=max(mean[[3,13]]),roll_rms=max(mean[[1,11]]),leg_sum2=sum(mean[leg]**2))
def csvwrite(fn,records):
    with open(D/'data'/fn,'w')as f:
        wr=csv.DictWriter(f,fieldnames=records[0].keys());wr.writeheader();wr.writerows(records)
if __name__=='__main__':
    g=[(d,x,b,t,0,0,0) for d,x,b,t in itertools.product([0,4,8,10,12,14],[-6,-4,-2,0,2,4],[0,6],[0,5,10])if not(d==0 and x>0 or d==14 and x>=0)]
    if len(sys.argv)>1 and sys.argv[1]=='test':
        start();t=time.time()
        for a in (g[18],(10,0,0,0,0,0,0),(0,0,0,0,0,0,0)): print(sample(a))
        print(time.time()-t);sys.exit()
    with mp.Pool(6,initializer=start)as pool:
        v=list(pool.imap(sample,g))
    csvwrite('coarse.csv',v)
    for r in sorted((a for a in v if a['err_ms']==0 and a['dx']>.30 and a['s']>5),key=lambda a:a['sat_pct'])[:6]:print(r)
