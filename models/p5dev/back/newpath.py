from analyze7 import *
def loadbase():
 global u0
 init7();u0=mod2(json.load(open('evo2.json'))[0][1])
def launch(seed):
 u=u0.copy()
 t,yaw,roll=seed
 u[t:36,0:2]=[yaw*RAD,roll*RAD];u[t:36,10:12]=-u[t:36,0:2]
 return u
def evaluatepre(v):
 u=launch(v)
 a=rerun(u,46)
 s=a[:,:7].max(axis=0)
 return [*v,*s,*a[-1,[8,9,10,16,18,19,20,21,22]]]
if __name__=='__main__':
 with Pool(3,initializer=loadbase)as pool:
  vals=np.array(pool.map(evaluatepre,[(i,y,r)for i in [32,33,34,35]for y in [-3,-1,0,1]for r in [-2,-4,-5,-7]]))
  np.save('prelim',vals)
  idx=np.argsort(vals[:,5]*4+vals[:,6]*14+vals[:,7]*25+abs(vals[:,11])*2+abs(vals[:,10]+121)+abs(vals[:,15]+70)*.3)
  for row in vals[idx[:6]]:print(np.round(row,2),flush=True)
