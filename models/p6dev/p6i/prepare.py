from pathlib import Path
import shutil,hashlib,json
D=Path(__file__).resolve().parent;P=D.parent;V=P/'vol3';B=V/'MicroDuck_SM30BL_fit';G=P/'alltop/P6G_Sim';H=D/'P6I_Sim';F=D/'P6I_FDM'
read=lambda p:json.loads(p.read_text())
save=lambda p,x:p.write_text(json.dumps(x,ensure_ascii=False,indent=1,allow_nan=False,default=lambda v:v.tolist())+'\n')
sha=lambda p:hashlib.sha256(p.read_bytes()).hexdigest()
if __name__=='__main__':
 for loc in [H,D/'baseline']:
  loc.mkdir(exist_ok=True)
  for s in ['P6','rl','checks']:
   shutil.copytree(G/s,loc/s,dirs_exist_ok=True,ignore=shutil.ignore_patterns('__pycache__','*.log','*.so','selftest.json','seat_intervals.json' if loc==H else '.ignore'))
  for f in [*(G.glob('*.py')),*(G.glob('*.npz'))]:shutil.copyfile(f,loc/f.name)
  f=loc/'P6/evaluate.py';t=f.read_text().replace('phase=phases)','phase=phases,torque=tau,vel=v)')
  assert 'torque=tau,vel=v'in t;f.write_text(t)
  (loc/'data').mkdir(exist_ok=True)
  for f in (G/'data').glob('*.np*'):shutil.copyfile(f,loc/'data'/f.name)
 for s in ['print','gauges','battery','licenses']:shutil.copytree(B/s,F/s,dirs_exist_ok=True)
 (F/'slicing').mkdir(exist_ok=True)
