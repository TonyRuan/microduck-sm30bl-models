"""Rebuild and verify the selected density cut in source-project coordinates."""
from extract import *
import csv
def read(fname):return json.loads((D/fname).read_text())
def main():
 t='r55';hlist=(1.55,1.2,1.05,.8)
 meta=read('robust.json')
 d=np.load(D/'robust.npz')
 assert len(d['rho'])==len(meta['history'])
 f=meta['history']; g=meta['gradient_test']
 expected=read('r55.json')['sha256'] if (D/'r55.json').exists() else None
 b,holes=make('robust',t,.55)
 r=read('r55.json')
 if expected:assert r['sha256']==expected
 vals={}
 for k in ['P6B','P6D',t]:
  vals[k]={}
  for h in hlist:
   a=assess(k,h,redo='--fresh' in sys.argv)
   if k!= 'P6B':vals[k][str(h)]=a['relative_stiffness']
   if k==t:assert a['sha256']==r['sha256']
 m=read('r55_sliced.json')
 assert m['sha256']==r['sha256']
 summary=dict(selected=t,density='robust.npz',windows=r['windows'],min_gap_between_holes_mm=r['gap_mm'],min_ground_gap_mm=r['ground_clearance_bound_mm'],sha256=r['sha256'],raw_variables=len(d['xy']),elements=[w['cells']for w in meta['fe']],load_cases=['z0','z-45','z+45','x0','x-45','x+45'],iterations=len(f),relative_derivative_error=abs(g['central']-g['adjoint'])/abs(g['central']),last_mean_physical_density_change=np.abs(d['rho'][-1]-d['rho'][-2]).mean(),last_max_physical_density_change=np.abs(d['rho'][-1]-d['rho'][-2]).max(),mean_design_mass_fraction=f[-1]['vol'],area_mm2=sum(r['area_mm2']),mass_g=m['mass'],filament_g=m['total_g'],relative_stiffness=vals)
 (D/'summary.json').write_text(json.dumps(summary,indent=2))
 with (D/'history.csv').open('w',encoding='utf-8-sig')as fp:
  wr=csv.writer(fp);wr.writerow(['step','penalty','objective','vol','max_raw_update','gray','mean_physical_update','max_physical_update'])
  for i,row in enumerate(f):
   delta=np.abs(d['rho'][i]-d['rho'][i-1])if i else np.zeros(len(d['xy']))
   wr.writerow([row[k] for k in ('step','penalty','objective','vol','max_update','gray')]+[delta.mean(),delta.max()])
 print('verified',summary['mass_g'],summary['relative_derivative_error'])
if __name__=='__main__':main()
