from tune import *
def test(idx,u):
 m,p,d=loadinit(idx);step(m,p,d,u[:50]);t0=time.time()
 print('CASE',idx)
 for i in range(50,100,4):
  vals=[]
  for j in [0,2,3,4,5,6]:
   us=u[i:i+10].copy()
   if j:
    us[:3,j]+=RAD*3
    if j<5:us[:3,j+10]-=RAD*3
   z,t,q=step(m,p,copy.copy(d),us);g=gravity(t)
   vals.append([g[2,0],t[2,26],g[9,0],t[9,26]])
  v=np.array(vals)
  print(i, v[0].round(2), '10frames ∆g',(v[1:,2]-v[0,2]).round(3),'3f ∆g',(v[1:,0]-v[0,0]).round(3))
  step(m,p,d,u[i:i+4])
if __name__=='__main__':
 test(0,R0);test(8,R0)
