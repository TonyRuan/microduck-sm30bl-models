from newyaw import *
SC=[(1,0,.75),(1,5,.75),(1,10,.75),(.85,0,.75),(.9,5,.75)]
if __name__=='__main__':
 vs=[]
 for name in ['stable','test20','A1','A2','A3','A5','A6','A7']:
  v=np.array(read(name+'.json')['parameters']);vs.append(v)
  u=v.copy();u[21]=.17;vs.append(u)
 pool(vs,'p1',SC+[(1.,0,.5)],1000)
