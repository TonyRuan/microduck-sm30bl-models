from cand import *
def run(f,c,seed):
 rng=np.random.default_rng(seed)
 path=read(f)[:int(sys.argv[4])]
 d0,U0=replay(path,c)
 print('start',details(d0).round(1),flush=True)
 ns=8;beam=[[0,d0,path,0,0]]
 best=999;trials=0
 for i in range(21):
  cand=[]
  for a,d,p0,pen0,minor in beam:
   for t in range(65 if i==0 else 10):
    frames=int(rng.integers(4,9))
    sr=rng.uniform(115,333)
    data=copy.copy(d);s=details(data)
    choices=[[-50,38,69,-45,41],[-50,32,70,-41,46],[-45,30,72,-42,23],[-42,24,70,-27,38],s[6:]]
    if s[0]<24:choices+=[[-40,12,63,-8,25],[-37,-6,54,-9,5],[-30,-27,25,5,2]]
    if s[0]<12:choices+=[[-33,-35,18,-8,-4],[-25,-23,7,-15,2]]*4
    template=choices[int(rng.integers(len(choices)))]
    target=np.clip(template+rng.normal(0,[8,10,8,10,12]),[-51,-75,-41,-49,-48],[39,44,73,12,49])
    goal=make(target);u=slew(data,np.tile(goal,(frames,1)),sr)
    z=step(data,u);trials+=1
    rej=max(z[0]-.004,0)*59 +max(z[6]-.05,0)*14+max(z[3]-7.6445,0)*58
    e=details(data)
    ang0,w,h,dx,_,fh=e[:6]
    pen=pen0+max(z[4]-155,0)*.02+rej+.007*z[7]
    if pen>55:continue
    score=.9*abs(ang0+12.7)+min(8,max(-7,w*2.9))-.14*min(202,h)+.6*max(-dx,-32)+max(fh-4,0)*.16+pen
    row=[score,data,p0+[[int(frames),float(sr),target.tolist(),z.tolist(),e.tolist()]],pen,minor]
    cand.append(row)
    if score<best:
     best=score;save('r'+str(seed)+'.json',row[2])
  if not cand:break
  cand.sort(key=lambda x:x[0]);beam=[]
  for x in cand:
   if not beam or min(np.linalg.norm(np.subtract(x[2][-1][4][6:],y[2][-1][4][6:]))for y in beam)>10:
    beam.append(x)
   if len(beam)>=ns:break
  for x in beam[:1]:print(seed,i,trials,len(cand),np.round([x[0],x[3]],2),details(x[1]).round(1),flush=True)
  save('rbeam'+str(seed)+'.json',[q[2] for q in beam])
if __name__=='__main__':run(sys.argv[1],sys.argv[2],int(sys.argv[3]))
