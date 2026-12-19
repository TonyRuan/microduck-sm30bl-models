from cand import *
def rec(f,c,split,profiles,track=False):
 d,U=replay(read(f+'.json')[:split],c)
 for frames,sr,target in profiles:
  u=slew(d,np.tile(make(np.array(target)),(frames,1)),sr);U.extend(u)
  for j in range(0,len(u),4):
   z=step(d,u[j:j+4])
   if track:print(details(d).round(1),'|',np.round(z[[0,3,4,6]],2),contacts(d))
 e,t=step(start(c)[0],np.array(U),True)
 print('sum',e.round(2))
 return d,U,t
if __name__=='__main__':
 d,U,t=rec(sys.argv[1],sys.argv[2],int(sys.argv[3]),json.loads(sys.argv[4]),True);np.save('sample.npy',t[:,:22])
