from refine import *
def get(s,n=30):
 records=np.loadtxt('r'+('l'if s==-1 else'r')+'.log')
 inds=np.where((records[:,3]==0)&(records[:,2]<13))[0]
 inds=inds[np.argsort(records[inds,2])[:n]]
 return records[inds]
def investigate(s,r,g,m,d,verbose=False):
 z=r[-13:];u=path(z,m,s,d,65);o=trial(m,copy.copy(d),u);v=score(m,o,s);stamp=tuple(r[:2].astype(int))
 t=up(o[:,3:7]);jr=m.jnt_range[1:];err=np.maximum(jr[:,0]-o[:,7:22],o[:,7:22]-jr[:,1])/R
 err[:,9]-=.050
 ever=np.max(err);ne=np.max(o[:,12])/R
 ok=(np.linalg.norm(v[:3]-[.98389,0,-.17874])<.04 and v[8]<.05 and ever<.04)
 if not ok and not verbose:return None
 bad=''
 for q in o[::13,:22]:
  hit=g.contacts(q)
  if hit:bad='_'.join(hit[0]);break
 if bad and not verbose:return None
 qz=o[-1,12]/R
 pitcherr=np.linalg.norm(v[:3]-[.98389,0,-.17874])*57
 joinerr=abs(qz-13.22)
 loss=pitcherr+joinerr*.75+max(ne-15.,0)*1.5+max(v[6]-6.,0)*4+max(v[7]-46,0)*.05+v[8]*2
 print(s,*stamp,round(loss,4),'E',round(pitcherr,3),round(joinerr,3),'speed',round(v[6],2),'impact',round(v[7],2),'peak',round(o[:,58].max(),2),'neck',round(ne,3),'err',round(ever,4),'tilt',np.round(v[:3],4),'qz',round(qz,2),bad,flush=True)
 if bad:return None
 return loss,z,stamp
def ranked(s,g,n):
 m,d=start(s);all=[]
 for r in get(s,n):
  result=investigate(s,r,g,m,d)
  if result is not None:all.append(result)
 return sorted(all,key=lambda r:r[0])
if __name__=='__main__':
 g=Guard(groups=True)
 for s in [-1,1]:
  all=ranked(s,g,int(sys.argv[1]));np.save('best'+str(s)+'.npy',np.array([z for _,z,_ in all]))
