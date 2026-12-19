from pathlib import Path
import sys
D=Path(__file__).resolve().parent
sim=Path(sys.argv[1]).resolve()
sys.path.insert(0,str(sim))
import drive as d
m=d.load('seat')
cfg=d.read(sim/'balance.gait.json')
for lag in (0,3):
 q=d.run(m,cfg,n=8,start=True,lag=lag,seed=12,record=D/(sys.argv[2]+str(lag)))
 print([q[k]for k in ('duration','mass_g','dx','alternations','p99','worst','sat_ms','pass')])
