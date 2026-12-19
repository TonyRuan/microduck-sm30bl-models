from cand import *
def run(f,c,base,seed):
 rng=np.random.default_rng(seed);U=np.load(f)
 d,_=start(c);step(d,U[:base]);frames=4
 print('start',row(d),flush=True)
 beam=[[d,U[:base],0,0]]
 for i in range(18):
  ix=base+i*frames;j=ix+frames
  cand=[]
  for d,p0,pen0,minor in beam:
   for t in range(100 if i==0 else 15):
    goal=U[min(j-1,len(U)-1),2:7]/RAD
    data=copy.copy(d);s=details(data)
    if rng.random()<.2:goal=s[6:]
    if s[0]>22 and rng.random()<.21:goal=np.array([-45,30,72,-31,41])
    if t==0:target=goal
    else:target=goal+rng.normal(0,[8,8,9,16,16])*rng.uniform(.2,1.7)
    target=np.clip(target,[-52,-74,-52,-52,-52],[48,44,75,14,52])
    action=make(target);action[9]=3*RAD
    u=slew(data,np.tile(action,(frames,1)),rng.uniform(190,340))
    z=step(data,u)
    e=details(data);pitch,w,h,dx,_,fh=e[:6]
    pen=pen0+max(z[4]-204,0)*.05+max(z[0]-.006,0)*145+max(z[3]-7.6445,0)*100
    score=1.12*abs(pitch+12.7)+np.clip(w,-4,4)*2.4-.14*min(202,h)+.3*max(-dx,-26)+max(fh-4,0)*.25+pen
    if pitch<5:score+=np.linalg.norm(e[6:]-st[2:7]/RAD)*.08+max(0,-w-1)*5
    if pitch>27:score+=max(-e[-2]-50,0)*.6+.14*max(-e[6]-48,0)
    cand.append([data,np.vstack((p0,u)),pen,score])
  cand.sort(key=lambda x:x[3]);beam=[]
  for x in cand:
   if not beam or min(np.linalg.norm(np.subtract(x[0].qpos[9:14],y[0].qpos[9:14]))for y in beam)>7*RAD:
    beam.append(x)
   if len(beam)>=9:break
  x=beam[0]
  print(i,ix,'v',np.round([x[2],x[3]],2),details(x[0]).round(1),flush=True)
  np.save('dir'+str(seed)+'_'+str(i)+'.npy',x[1])
  if abs(ang(x[0].qpos)+12)<13:np.save('cand'+str(seed)+'_'+str(i)+'.npy',np.stack([x[1]for x in beam]))
if __name__=='__main__':run(sys.argv[1],sys.argv[2],int(sys.argv[3]),int(sys.argv[4]))
