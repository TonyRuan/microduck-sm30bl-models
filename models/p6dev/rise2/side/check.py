from compare import *
if __name__=='__main__':
 mid=np.load('v2.npy')
 lands={k:np.load(k+'_land.npy') for k in U}
 us=assemble('adaptive',mid,lands)
 vo=assemble('baseline_landing',mid,U)
 for tag,u in [('adaptive',us),('baseline_landing',vo)]:
  x=compare(u,range(32),tag)
  for k in U:
   rows=np.array([i for i,a in enumerate(jobs)if a['case']==k])
   y=x[rows]
   print(k,rows[y[:,6]>0],rows[y[:,15]>0],rows[y[:,14]>0],np.round(y[:,[10,11,13,19,20,21,22]].max(0),2),flush=True)
