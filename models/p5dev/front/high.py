from cand import *
def high(seed,c):
 rng=np.random.default_rng(seed)
 d0,z0=start(c)
 print('start',details(d0).round(1),flush=True)
 ns=9
 beam=[[0,d0,[],0,0]]
 best=999;trials=0
 for i in range(18):
  cand=[]
  for a,d,p0,pen0,minor in beam:
   for t in range(84 if i==0 else 11):
    frames=int(rng.integers(4,10))
    sr=rng.uniform(130,340)
    data=copy.copy(d);s=details(data)
    choices=[[-48,25,-20,-40,41],[-22,14,15,-43,35],[-42,-4,28,-49,46],[-42,39,26,-32,50],s[6:]]
    if s[0]<35:choices+=[[-37,0,35,-48,45],[-43,25,-35,-32,33]]
    template=choices[int(rng.integers(len(choices)))]
    target=np.clip(template+rng.normal(0,[14,17,24,16,21]),[-51,-78,-50,-52,-50],[50,43,69,12,51])
    goal=make(target);U=slew(data,np.tile(goal,(frames,1)),sr)
    z=step(data,U)
    trials+=1
    rej=max(z[0]-.004,0)*99 +max(z[6]-.15,0)*35+max(z[3]-7.6445,0)*58
    e=details(data)
    ang0,w,h,dx,_,fh=e[:6]
    pen=pen0+max(z[4]-155,0)*.025+rej+.02*z[7]
    if pen>75:continue
    score=max(ang0,-10)*.64+min(3,max(-15,w*4))-.29*min(199,h)+.45*max(-dx,-20)+max(fh-8,0)*.11+pen
    row=[score,data,p0+[[int(frames),float(sr),target.tolist(),z.tolist(),e.tolist()]],pen,minor]
    cand.append(row)
    if score<best:
     best=score;save('h'+str(seed)+'.json',row[2])
  if not cand:break
  cand.sort(key=lambda x:x[0]);beam=[]
  for x in cand:
   if not beam or min(np.linalg.norm(np.subtract(x[2][-1][4][6:],y[2][-1][4][6:]))for y in beam)>14:
    beam.append(x)
   if len(beam)>=ns:break
  for x in beam[:1]:print(seed,i,trials,len(cand),np.round([x[0],x[3]],2),details(x[1]).round(1),flush=True)
  save('hbeam'+str(seed)+'.json',[q[2] for q in beam])
if __name__=='__main__':high(int(sys.argv[1]),sys.argv[2])
