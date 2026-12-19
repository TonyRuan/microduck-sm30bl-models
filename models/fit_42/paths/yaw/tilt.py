from common import *
sys.path.insert(0,str(FIT/'checks'))
from joined import *
from scipy.optimize import differential_evolution
class Tilt:
 def __init__(self,st,s):
    self.st=st;self.s=s
    name='left' if s==1 else 'right'
    self.a=st.names.index(name+'_yaw_roll')
    self.B=[st.names.index(name+'_hip_yaw/'+b) for b in ['F01_fixed_saddle','F02_moving_fork','F03_drive_cheek','moving_hardware']]
    self.req=fcl.DistanceRequest(enable_nearest_points=True)
 def evaluate(self,q,theta,y,x=0.,detail=False):
    r,t=about([1,0,0],[4.86,self.s*18.,175.],theta*self.s)
    t+=np.array([x,self.s*y,-q])
    m=self.st.solids[self.a]
    m.setTransform(fcl.Transform(r,t))
    result=[]
    for i in self.B:
        res=fcl.DistanceResult()
        d=fcl.distance(m,self.st.solids[i],self.req,res)
        result.append(d)
        if detail and d<.02:print(i,round(d,6),np.round(res.nearest_points[0],5),flush=True)
    m.setTransform(fcl.Transform())
    return np.array(result)
if __name__=='__main__':
 st=FinalBench()
 for s in (1,-1):
    m=Tilt(st,s)
    for q in [1.25,2.,2.5,3.,3.5,4.,4.5,5.]:
        print(s,q,flush=True)
        for x in [0.,-.0005,.0005]:
            print(x,m.evaluate(q,min(11.,2.5*q),.12*min(4.4,q),x,True).round(5),flush=True)
