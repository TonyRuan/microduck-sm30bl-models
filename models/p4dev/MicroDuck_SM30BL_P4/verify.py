"""Run from a clean extract. SHA256 files are relative to the directory of this script."""
from pathlib import Path
import csv,hashlib,json,zipfile
import numpy as np
import mujoco as mj
R=Path(__file__).resolve().parent
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def read(p):return json.loads(p.read_text())
def validate():
 rows=(R/'SHA256SUMS').read_text().splitlines()
 for row in rows:
  h,n=row.split('  ',1);assert sha(R/n)==h,n
 print(len(rows),'files verified')
 for f in ['打印件清单.csv','分盘清单.csv']:
  count=0
  with (R/f).open(encoding='utf-8-sig') as stream:
   it=csv.reader(stream);next(it)
   for row in it:
    p=R/row[0];assert sha(p)==row[-1],p;count+=1
    if p.suffix=='.3mf':
     with zipfile.ZipFile(p) as z: assert z.testzip() is None
  print(f,count)
 for name in ('balance','trainer'):
  xml=R/'simulation'/(name+'.xml')
  m=mj.MjModel.from_xml_path(str(xml))
  assert m.nu==15 and m.nq==22 and abs(m.opt.timestep-.001)<1.e-10
  parts=read(xml.with_suffix('.mass.json'))
  for i in range(1,m.nbody):
   mass=sum(a['mass_g']for a in parts if a['body']==m.body(i).name)*.001
   np.testing.assert_allclose(mass,m.body_mass[i],atol=1.e-8)
  print(name,'kg',m.body_mass.sum())
 assert sha(R/'battery/print/rear_tray.stl')==sha(R/'print/rear_tray.stl')
 count=0
 for report in (R/'checks').glob('cad_*_full.json'):
  k=report.name[4:-10];src=R/'results'/(k+'.npz')
  if not src.exists():src=R/'recovery/results'/src.name
  j=read(report);assert j['sha256']==sha(src)and j['clashes']==0 and j['stride']==1,k
  with np.load(src)as a:assert a['qpos'].shape==(j['count'],22)
  count+=j['count']
 assert count==168000
 print(count,'CAD poses including chain prefixes')
 for file in ('chain','chain_fb'):
  case=read(R/'results'/(file+'.json'))['case']
  base=np.load(R/'recovery/results'/(case+'.npz'))['qpos']
  np.testing.assert_array_equal(np.load(R/'results'/(file+'.npz'))['qpos'][:len(base)],base)
 print('continuous transitions OK')
if __name__=='__main__':validate()
