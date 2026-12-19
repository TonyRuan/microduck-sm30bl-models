from reflex import *
def pars(a=0,b=0):
 m=build(XML);ps=json.loads((D/'expanded/side_params.json').read_text())
 for s,n,j in [(-1,'left',a),(1,'right',b)]:
  z=np.load('fall'+str(s)+'.npy')[j];v=ps[n];v['brace_rad']=pretarget(m,z,s).tolist()
  p,q,r=list(map(round,z[-3:]));v['brace_ticks']=[p,max(0,q-p),r]
 (D/'v3/side_params.json').write_text(json.dumps(ps,indent=2)+'\n')
if __name__=='__main__':pars(*map(int,sys.argv[1:]))
