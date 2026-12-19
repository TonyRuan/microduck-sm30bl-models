from search import *
sys.path.insert(0,str(D.parents[1]/'p2study/push'))
from ballistic import Test
def quick(names,xml=S/'balance.xml'):
 t=Test(xml)
 for n in names:
  x=np.load(n+'.npz');u=x['act']
  print(n,x['rate'],np.max(abs(np.diff(np.vstack([t.ctrl,u]),axis=0)))/DEG/.02)
  for m in ['hold','linear']:
   a=t.score(u,65,m,True)
   print(m,*[round(a['jump'][k],4)for k in ['rise_mm','clearance_mm','flight_ms','takeoff_m_s']],*[round(a[k],4)for k in ['max_tilt_deg','out_deg','end_tilt_deg','other_contacts','speed_rad_s','n_flights','end_mm']])
if __name__=='__main__':quick(sys.argv[1:])
