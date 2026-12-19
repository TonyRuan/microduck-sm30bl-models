from batch import *
from breed import ids
def profile(v,name):
 p=read(S/'tuned.json')
 p['source']='P1, contact-aware gait trial'
 p['search']='Closed-loop screening on changed support polygon'
 for i,t in zip(ids,v):p['parameters'][i]=t
 save(D/(name+'.json'),p)
def test():
 a=read(D/'tunedA.json'); names={'m10':['m10','b10','b12','balance'],'n10':['n10','e10','e12','balance'],'f10':['f10','a10','a12','balance']}
 opts=[]
 for k,l in names.items():
  ranked=sorted([v for v in a if v['name']==k and v['gen']>=9],key=lambda v:v['loss'])
  used=[]
  for v in ranked:
   if len(used)>=3:break
   if any(np.linalg.norm(np.array(v['u'])-w)<.08 for w in used):continue
   used.append(v['u']);pf=k+'v'+str(len(used));profile(v['u'],pf)
   for tag in l:opts.append((tag,pf,2,20,1.,0,.75,0.,0.,8765,False))
 batch(opts,'duel',7)
if __name__=='__main__':test()
