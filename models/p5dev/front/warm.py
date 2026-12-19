from cand import *
def objective(e,d,z,stage):
 theta,w,h,dx,_,fh=e[:6];p,k,a,n,g=e[6:];phi=theta-n
 omega=w-d.qvel[11]
 score=abs(theta+11)*1.2+.44*np.maximum(0,phi-30)+.23*np.maximum(0,-dx+20)+.5*np.maximum(0,151-h)+.06*np.maximum(0,200-h)+.07*np.maximum(0,fh-5)+np.clip(w,-4,3)*1.1+np.clip(omega,-4,3)*2
 return score
def run(f,c,base,seed):
 rng=np.random.default_rng(seed);U=np.load(f)
 d,_=start(c);step(d,U[:base]);frames=5
 print('start',row(d),flush=True)
 beam=[[d,U[:base],0,0]]
 for i in range(19):
  ix=base+i*frames;j=ix+frames
  cand=[]
  for d,p0,pen0,minor in beam:
   for t in range(146 if i==0 else 15):
    data=copy.copy(d);s=details(data)
    options=[[-46,36,52,8,-45],[-49,27,61,-12,-38],[-51,25,58,-21,36],[-50,30,66,11,42],s[6:]]
    if i<5:options+= [[-50,34,34,-20,-42],[-51,21,27,-24,20]]
    if s[0]<20:options=[[-40,19,56,9,-37],[-20,-9,30,-4,-3],[-39,-10,52,-12,13],s[6:]]
    goal=options[int(rng.integers(len(options)))]
    target=np.clip(goal+rng.normal(0,[8,10,15,18,22])*rng.uniform(.1,1.6),[-52,-74,-51,-51,-51],[35,44,74,14,51])
    action=make(target);action[9]=3*RAD
    u=slew(data,np.tile(action,(frames,1)),rng.uniform(180,340))
    z=step(data,u)
    e=details(data);pitch,w,h,dx,_,fh=e[:6]
    pen=pen0+max(z[4]-175,0)*.025+max(z[0]-.007,0)*102+max(z[3]-7.6445,0)*100
    if pen>120:continue
    score=objective(e,data,z,i)+pen
    cand.append([data,np.vstack((p0,u)),pen,score,e])
  if not cand:break
  cand.sort(key=lambda x:x[3]);beam=[]
  for x in cand:
   if not beam or min(np.linalg.norm(np.subtract(x[4][6:],details(y[0])[6:]))for y in beam)>16:
    beam.append(x[:4])
   if len(beam)>=12:break
  x=beam[0]
  print(i,ix,'v',np.round([x[2],x[3]],2),details(x[0]).round(1),flush=True)
  np.save('wm'+str(seed)+'_'+str(i)+'.npy',x[1])
  np.save('warm'+str(seed)+'_'+str(i)+'.npy',np.stack([v[1]for v in beam]))
if __name__=='__main__':run(sys.argv[1],sys.argv[2],int(sys.argv[3]),int(sys.argv[4]))
