from source.fit import *
import csv,hashlib
def match(case,ix,key,action):
 a=data(case)[ix]
 m,p,d=setupjob(a);z,t,q=step(m,p,d,action,True)
 prefix='aud/'+key+'_'+str(ix)
 cad={}
 if key!='original':
  loaded=np.load(prefix+'.npz')['qpos']
  assert np.array_equal(loaded,q)
  meta=read(Path(prefix+'_cad.json'))
  assert hashlib.sha256(Path(prefix+'.npz').read_bytes()).hexdigest()==meta['sha256']
  cad=dict(intersection_ms=meta['other'],secondary_ms=len(meta['secondary_risk_ms']),sha256=meta['sha256'])
 peak=lambda v:np.max(np.convolve(v,np.full(5,.2),'valid'))
 return dict(case=case,entry=ix,source=['stress','blind','holdout','paired','paired'][ix//5]if ix<23 else 'nominal',profile=key,tag=a.get('tag',case),mass_g=a.get('g',235),mu=a.get('mu',.75),pitch=a.get('pitch',0),roll=a.get('roll',0),torque_ratio=a.get('ratio',1),delay=a.get('lag',0),head_N=peak(z[:,6]),overall_N=peak(z[:,4:8].sum(1)),stop_Nm=np.max(z[:,:4]),yaw_min=np.min(q[:,14])/RAD,yaw_max=np.max(q[:,14])/RAD,roll_min=np.min(q[:,15])/RAD,roll_max=np.max(q[:,15])/RAD,right_hip_yaw_max=np.max(q[:,17])/RAD,**cad)
if __name__=='__main__':
 a=reassemble(False);b=reassemble(True);rows=[]
 for k in keys:
  for name,x in [('original',U[k][:100]),({'fr':'dx1','fl':'fl555','fb':'fb404'}[k],a[k])]+([('al1',b['fr'])]if k=='fr'else []):
   z=[match(k,i,name,x)for i in range(24)]
   rows.extend(z)
   print(k,name, np.percentile([v['head_N']for v in z],[50,90,100]),np.percentile([v['overall_N']for v in z],[50,90,100]),flush=True)
 with open('landing_development.csv','w')as f:
  w=csv.DictWriter(f,fieldnames=list(rows[-1]))
  w.writeheader();w.writerows(rows)
