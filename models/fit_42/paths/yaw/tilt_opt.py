from tilt import *
from scipy.optimize import minimize
st=FinalBench(); L=Tilt(st,1);R=Tilt(st,-1)
for q in [1.25,2.,2.75,3.,3.25,3.5,3.75,4.,4.5,5.,6.,8.]:
 def cost(x):
    d=L.evaluate(q,x[0],x[1])
    return -min(d[:3])-.018*np.minimum(d[:3],.3).sum()
 res=differential_evolution(cost,[(max(q*1.1,1.5),min(12.,q*3.65)),(-.2,.75)],popsize=5,maxiter=6,polish=False,seed=555)
 print(q,res.x.round(3),L.evaluate(q,*res.x).round(4),R.evaluate(q,*res.x).round(4),flush=True)
