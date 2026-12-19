from basics import *
import brace,train_brake
from multiprocessing import Pool
def init():
 def model():return guard(head_guard=True)
 guard=brace.model
 brace.model=model
 brace.init();train_brake.init()
def paired(u):
 case,x,seed=u
 if case=='balance':
  return [train_brake.trial((w,x,seed))for w in (np.zeros(15),W)]
 return [brace.trial((case,w,seed))for w in (np.zeros(15),np.array(acts[case]['x']))]
acts=read(D/'brace.json');W=np.array(read(D/'reflex.json')['W'])
if __name__=='__main__':
 rng=np.random.default_rng(41742)
 with Pool(5,initializer=init)as pool:
  out={}
  for k in ('ff','fb','fl','fr','balance'):
   v=[(k,float(rng.uniform(.31,.41)if j%2 else -rng.uniform(.16,.26)),int(rng.integers(50000,99999)))for j in range(64 if k=='balance' else 24)]
   values=np.array(pool.map(paired,v,chunksize=1))
   out[k]=dict(cases=v,data=values,mean=values.mean(axis=0),median=np.median(values,axis=0))
   print(k,values.mean(axis=0).round(3),np.sum(values[:,0,1]>values[:,1,1]),flush=True)
   save('blind.json',out)
