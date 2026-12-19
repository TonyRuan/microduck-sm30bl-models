"""Search a short symmetric open-loop command from a settled stance. No model or power changes."""
from pathlib import Path
D=Path(__file__).resolve().parent
import sys, numpy as np,json,xml.etree.ElementTree as et
sys.path.insert(0,str(D.parents[1]))
from bench import World,DT,N,SLEW
import mujoco as mj
from mujoco.rollout import rollout
import cma

def make_model():
    w=World('biped')
    tree=et.parse(w.dir/'scene.xml')
    tree.find('compiler').set('meshdir',str(w.dir/'assets'))
    s=tree.find('sensor'); s.clear()
    for k in ['subtreecom','subtreelinvel']:et.SubElement(s,k,body='torso')
    for leg in ['left','right']:
        for k in ('framepos','framexaxis','frameyaxis'):
            et.SubElement(s,k,objtype='site',objname=leg+'_sole')
    et.SubElement(s,'framezaxis',objtype='xbody',objname='torso')
    m=mj.MjModel.from_xml_string(et.tostring(tree.getroot(),encoding='unicode'))
    d=mj.MjData(m);mj.mj_resetDataKeyframe(m,d,m.key('stand').id)
    mj.mj_step(m,d,nstep=400)
    initial=np.empty(mj.mj_stateSize(m,mj.mjtState.mjSTATE_FULLPHYSICS));mj.mj_getState(m,d,initial,mj.mjtState.mjSTATE_FULLPHYSICS)
    return w,m,initial,d.qacc_warmstart.copy()
segments=[6,4,3,2,1,1,1,1,1,2,3,4,6]
def setup(w,p,v):
    mult=v/120.
    du=np.repeat(np.clip(p.reshape(-1,len(segments),3),-1,1),segments,axis=1)
    offset=np.cumsum(du,1)*(mult*SLEW)
    # Stops are deliberately not used to reverse or create energy.
    maxq=np.radians([35,25,24]);minq=np.radians([-25,-30,-27])
    offset=np.clip(offset,minq,maxq)
    decay=mult*SLEW*np.arange(1,17)
    end=offset[:,-1:]
    tail=np.sign(end)*np.maximum(0,np.abs(end)-decay[None,:,None])
    offset=np.concatenate([offset,tail,np.zeros_like(tail[:,:6])],axis=1)
    u=np.tile(w.u0,(len(p),offset.shape[1],1))
    u[:,:,2:5]+=offset;u[:,:,7:]-=offset
    return u
def score(w,m,q,s,v,mode,refine=False):
    # Conservative sole support approximation, slightly tapered toe and heel.
    left=s[:,:,8]-.03995*np.abs(s[:,:,11])-.026*np.abs(s[:,:,14])
    right=s[:,:,17]-.03995*np.abs(s[:,:,20])-.026*np.abs(s[:,:,23])
    low=1000*np.minimum(left,right)
    tilt=np.linalg.norm(s[:,:,24:]-w.initial_R[:,2],axis=2)
    com=s[:,:,:3]*1000.
    xy=com[:,:,:2]-w.initial_com[:2]*1000.
    shift=np.linalg.norm(xy,axis=2)
    rise=np.clip(s[:,:,5],0,.5)
    lift=np.clip(low,-1,20.)
    n=len(s);ii=np.arange(n);t=np.arange(s.shape[1])[None,:]
    mm=lift+.8*np.minimum(lift,1)+5*rise + 10*rise*np.clip(lift/.30,0,1)
    j=240+np.argmax(mm[:,240:-430],axis=1)
    k=240+np.argmax(low[:,240:-430],axis=1)
    win=(abs(t-k[:,None])<60)
    airtime=np.sum(win*np.clip((lift-.01)/.12,0,1),axis=1)
    rise_com=np.max(np.where(win,com[:,:,2],0),axis=1)
    qh=q[:,:,8:18];wv=np.abs(q[:,:,24:34])
    out=np.maximum(qh-m.jnt_range[1:,1],m.jnt_range[1:,0]-qh).max(axis=(1,2)).clip(min=0)
    knee=np.maximum(0,qh[:,:,3].max(1)-np.radians(27))
    speed=wv.max(axis=(1,2))
    ok=np.maximum(0,tilt.max(1)-.23)+2*np.maximum(0,tilt[:,-1]-.06)
    quality=mm[ii,j]+4*lift[ii,k]+.20*airtime+.02*(rise_com-138.)
    if mode==1:quality+=8*rise[ii,j]+6*lift[ii,k]
    if mode==2:quality+=.15*airtime+12*rise[ii,j]+.08*(rise_com-138.)
    quality-=250*ok+.12*np.maximum(shift.max(1)-15,0)+.45*np.maximum(shift.max(1)-25,0)+.10*shift[:,-1]
    quality-=300*out+150*knee+(43 if refine else 4)*np.maximum(0,speed-(5.75 if refine else 6.))+.1*np.maximum(0,speed-4.)
    quality-=np.linalg.norm(q[:,-1,18:24],axis=1)*.4
    quality-=.2*np.maximum(0,100.-com[:,:,2].min(1))
    cols=[quality,lift[ii,k],rise[ii,j],rise_com,airtime,tilt.max(1),np.degrees(qh[:,:,3].max(1)),speed,j,k,shift.max(1)]
    return np.array(cols).T
def run1(rate,seed,generations,name,mode=0,base=None,refine=False):
    if (D/f'{name}.npz').exists():raise FileExistsError('Provide an unused experiment name')
    w,m,i,warm=make_model()
    data=mj.MjData(m)
    v0=np.array([[.42,.72,.30],[.25,.20,-.03],[.38,.55,.6],[-.6,-1,-.45],
                 [-.5,-1,-.46],[-.5,-1,-.55],[-.5,-1,-.5],[.5,1,.5],[.5,1,.5],[.2,.5,.3],[0.,0.,0.],[0.,0.,0.],[0.,0.,0.]])
    v0[:3]*=120./rate
    if base is not None:v0=np.clip(np.load(D/f'{base}.npz')['v'].reshape(-1,3),-1,1)
    if refine:v0*=min(1.,240./rate)
    es=cma.CMAEvolutionStrategy(v0.ravel(),(.095 if refine else .14) if base else .27*(120./rate)**.5,dict(popsize=18,seed=seed,verbose=-9))
    best=-1e7
    for g in range(generations):
        pop=es.ask()
        u=setup(w,np.array(pop),rate)
        state,s=rollout(m,data,i,np.repeat(u,N,axis=1),initial_warmstart=warm)
        out=score(w,m,state,s,rate,mode,refine)
        es.tell(pop,-out[:,0])
        j=np.argmax(out[:,0])
        if out[j,0]>best:
            best=out[j,0]
            seq=np.vstack([np.tile(w.u0,(20,1)),u[j],np.tile(w.u0,(70,1))])
            np.savez(D/f'{name}.npz',ctrl=seq,v=pop[j],dt=.02,summary=out[j],rate=rate)
            print(g,np.round(out[j],3),flush=True)
if __name__=='__main__':
    run1(int(sys.argv[1]),int(sys.argv[2]),int(sys.argv[3]),sys.argv[4],int(sys.argv[5]),sys.argv[6] if len(sys.argv)>6 else None,"--refine" in sys.argv[7:])
