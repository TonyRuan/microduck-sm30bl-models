from cand import *
def run(f,c,n,s):
 path=read(f+'.json')[:n]
 rng=np.random.default_rng(s)
 d,u=replay(path,c)
 print('start',details(d).round(1))
 best=1e9;top=[]
 for i in range(520):
  data=copy.copy(d)
  r=rng.uniform(60,292)
  dest=np.array([rng.uniform(-51,-35),rng.uniform(20,40),rng.uniform(58,74),rng.uniform(-48,-15),rng.uniform(14,47)])
  seq=slew(data,np.tile(make(dest),(25,1)),r)
  out,t=step(data,seq,True)
  a=ang(t)
  score=a+.001*t[:,61]+np.maximum(t[:,62]-.005,0)*83+np.maximum(t[:,64]-.9,0)*12+np.maximum(t[:,63]-7.644,0)*50+1.5*t[:,26]-.15*1000*(t[:,2]-.15)
  j=np.argmin(score[19::20]);v=score[19+20*j]
  if v<best:
   best=v
   save('pulse'+str(s)+'.json',path+[[int(j+1),r,dest.tolist()]])
   print(s,i,round(v,1),j+1,round(r),dest.round(1),a[19+20*j].round(1),t[19+20*j,[2,26,62,63,64]].round(3),flush=True)
if __name__=='__main__':run(sys.argv[1],sys.argv[2],int(sys.argv[3]),int(sys.argv[4]))
