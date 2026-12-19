from cand import *
def run(f,c,seed):
 rng=np.random.default_rng(seed)
 path=read(f+'.json');d,U=replay(path,c)
 print('start',details(d).round(1),flush=True)
 beam=[[0,d,path,0,0]];best=999;trials=0
 for i in range(23):
  cand=[]
  for a,d,p0,pen0,minor in beam:
   for t in range(86 if i==0 else 12):
    frames=int(rng.integers(2,7))
    sr=rng.uniform(110,340)
    data=copy.copy(d);s=details(data)
    if s[0]>15:choices=[[-48,30,70,-14,25],[-42,31,70,-36,45],[-38,20,70,-8,15],[-51,31,57,-27,32],s[6:]]
    elif s[0]>2:choices=[[-41,20,70,1,24],[-43,27,63,-13,3],[-38,3,54,-12,21],[-23,-13,50,-4,16],s[6:]]
    else:choices=[[-35,-14,44,-4,7],[-28,-34,12,-7,3],[-29,-36,0,-7,0],s[6:]]
    template=choices[int(rng.integers(len(choices)))]
    target=np.clip(template+rng.normal(0,[12,14,11,15,20]),[-52,-74,-51,-51,-51],[44,44,74,12,48])
    goal=make(target);u=slew(data,np.tile(goal,(frames,1)),sr)
    z=step(data,u);trials+=1
    e=details(data);pitch,w,h,dx,_,fh=e[:6]
    pen=pen0+max(z[4]-230,0)*.015+max(z[0]-.005,0)*9 +max(z[6]-1.45,0)*4+max(z[3]-7.6445,0)*19
    score=1.19*abs(pitch+12.7)+np.clip(w,-4,3)*2-.17*min(202,h)+.32*max(-dx,-26)+max(fh-4,0)*.28+pen
    if pitch<6:score+=np.linalg.norm(e[6:]-st[2:7]/RAD)*.085+max(0,-w-1)*4
    row=[score,data,p0+[[frames,sr,target.tolist(),z.tolist(),e.tolist()]],pen,minor]
    cand.append(row)
    if score<best:
     best=score;save('f'+str(seed)+'.json',row[2])
  if not cand:break
  cand.sort(key=lambda x:x[0]);beam=[]
  for x in cand:
   if not beam or min(np.linalg.norm(np.subtract(x[2][-1][4][6:],y[2][-1][4][6:]))for y in beam)>9:
    beam.append(x)
   if len(beam)>=8:break
  for x in beam[:1]:print(seed,i,trials,len(cand),np.round([x[0],x[3]],2),details(x[1]).round(1),flush=True)
  save('fbeam'+str(seed)+'.json',[q[2] for q in beam])
if __name__=='__main__':run(sys.argv[1],sys.argv[2],int(sys.argv[3]))
