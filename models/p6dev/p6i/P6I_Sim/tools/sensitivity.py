"""Diagnostic only. Keep CAD-calibrated F01/shin and thigh/shin contacts, replace only software knee end reaction by a guard outside contact. Does not write XML."""
from pathlib import Path
H=Path(__file__).resolve().parent.parent
import sys
sys.path.insert(0,str(H))
from run import cases,one,Pool,save
import probe.seat as seat
base=seat.apparatus
def alt(args):
 m=base(args)
 for j,edge,sg in [(4,1,1),(14,0,-1)]:
  assert abs(m.jnt_range[j,edge]-sg*50*seat.RAD)<1e-6
  m.jnt_range[j,edge]=sg*56*seat.RAD
 return m
def test(a):
 seat.apparatus=alt
 return one((a,'new','sensitivity',H/'out/sensitivity_new'))
if __name__=='__main__':
 out=H/'out/sensitivity_new';out.mkdir(exist_ok=True)
 with Pool(3)as p:rows=p.map(test,cases('nominal'))
 save(out/'summary.json',rows);print(sum(x['getup']for x in rows))
