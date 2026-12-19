from finalshape import *
import subprocess
def makefiles(i):
 p=D/f'm{i}_x0';(p/'print').mkdir(parents=True,exist_ok=True)
 v=load(D/'scan'/str(i)/'meta.json')
 for s in ['left','right']:
  k=s+'_shin';f=p/(k+'.stl');pf=p/'print'/f.name
  shape=candidate(side=s,**v['params'])
  for tol in [v['tol'],.003,.005,.012,.02]:
   m=tri(shape.simplify(tol)if tol else shape);m.export(f);m=tm.load(f)
   T=np.diag([-1.,1.,-1.,1.]);T[:3,3]=-m.copy().apply_transform(T).bounds[0]
   m.copy().apply_transform(T).export(pf);mp=tm.load(pf)
   if m.is_volume and m.body_count==1 and mp.is_volume and mp.body_count==1:break
  else:raise ValueError('mesh')
  q=load(baseline/(k+'.json'));print(i,s,m.volume,flush=True)
  engine=Path('/tmp/microduck-slicer-cj4j/wasm')
  trial=json.loads(subprocess.check_output(['node',str(R/'release15/slice.mjs'),str(engine/'package/dist'),str(engine/'defs'),'frame',k,'grid35',str(p/'print')]))
  dump(p/(k+'_slice.json'),trial)
  assert not trial['skips'] and trial['sha256']==sha(pf),trial['skips']
  out=dict(ports=q['ports'],shift=q['shift'],sha256=sha(f),print_sha256=sha(pf),T=T,mass_g=trial['mass'],mass_method='CuraEngine PETG grid35 1.27',com_cad_mm=m.center_mass,unit_inertia_m2=m.moment_inertia/m.volume*1e-6,volume_mm3=m.volume,bounds=m.bounds,params=v['params'],tol=tol)
  dump(p/(k+'.json'),out)
  print(i,s,trial['mass'],flush=True)
if __name__=='__main__':
 for i in sys.argv[1:]:makefiles(int(i))
