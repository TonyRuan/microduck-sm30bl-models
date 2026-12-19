from rank import *
from reflex import *
def evaluate(g,m,d,s,z):
 u=reflex(m,d,z,s);u=np.vstack([u,np.tile(u[-1],(48,1))])
 o=trial(m,copy.copy(d),u);v=score(m,o,s)
 jr=m.jnt_range[1:];tilt=up(o[:,3:7]);err=np.maximum(jr[:,0]-o[:,7:22],o[:,7:22]-jr[:,1])/R;err[:,9]-=.045
 dist0=np.linalg.norm(tilt[-1]-[.72,s*.63,-.29])
 if np.max(err)>.04 or dist0>.18:return None
 for q in o[:1050:16,:22]:
  hit=g.contacts(q)
  if hit:return hit[0]
 return (round(v[7],2),round(v[6],2),round(np.max(err),4),np.round(tilt[-1],3))
if __name__=='__main__':
 g=Guard(groups=True);m=build(XML)
 for s in [1,-1]:
  d=setup(m,'fr'if s>0 else'fl');all=[]
  for fn in (['explore8','explore3']if s>0 else['fll']):
   records=np.loadtxt(fn+'.log')
   for j in np.argsort(records[:,2])[:12]:
    z=records[j,-15:];row=evaluate(g,m,d,s,z)
    print(s,fn,j,row,flush=True)
    if row and not isinstance(row[0],str):all.append((row[0]+max(0,row[1]-7.6)*14,z))
  np.save('fall'+str(s)+'.npy',np.array([z for _,z in sorted(all,key=lambda v:v[0])]))
