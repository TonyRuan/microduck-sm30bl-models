"""Stress trials only. Each design keeps its own known walking parameters."""
from pathlib import Path
import json,multiprocessing as mp,tempfile
import forward as f
D=Path(__file__).resolve().parent;REF=f.PARAMS
def test(cfg):
 name,ratio,lag=cfg
 f.PARAMS=D/'diagnostic/pod_diagnostic_parameters.json' if name=='pod' else REF
 with tempfile.TemporaryDirectory() as tmp:
  res=f.benchmark(f.SCENES[name],20.,ratio,lag,Path(tmp)/name)
  r={k:res[k] for k in ['ratio','lag_ms','seconds','reason','detail','fell','dx_m','dy_m','peak_tilt_deg','forward','alternations','median_lift_mm','loaded_slip_mm_s','any_leg_hit_pct','worst_leg_rms_Nm']}
  print(name,ratio,lag,r['seconds'],r['reason'],round(r['dx_m'],2),r['forward'],round(r['any_leg_hit_pct'],1),flush=True)
  return dict(name=name,**r)
if __name__=='__main__':
 with mp.Pool(4) as pool:r=pool.map(test,[(n,ratio,lag)for n in ('original','full','pod') for ratio,lag in [(1.,0),(.9,0),(.8,0),(.7,0),(1.,2),(1.,5),(.8,5)]],chunksize=1)
 (D/'derate.json').write_text(json.dumps(r,indent=2))
