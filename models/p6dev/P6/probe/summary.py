"""Cross-check hashes, separate the three designed seat pairs, and retain all raw CAD results."""
from pathlib import Path
import sys,hashlib,csv
here=Path(__file__).resolve().parent
sys.path.insert(0,str(here.parent))
from core import *
def scan(tag):
 b=here/'runs' if tag!='challenge'else D/'failed'
 f=b/(tag+'.npz');j=read(f.with_suffix('.json'));c=read(b/(tag+'_cad.json'));z=np.load(f)
 assert hashlib.sha256(f.read_bytes()).hexdigest()==c['sha256']
 pairs={'neck_pitch/F02_moving_fork <> neck_front':(5,-1,55.0249,56.948),'left_hip_pitch/F02_moving_fork <> left_thigh':(2,-1,54.0249,54.578),'right_hip_pitch/F02_moving_fork <> right_thigh':(12,1,54.0249,54.578)}
 bad=np.zeros(c['count'],bool);t=z['stop'];q=z['qpos'];near=[]
 for k,ids in c['hits'].items():
  if k not in pairs:bad[ids]=True;continue
  i,sgn,on,off=pairs[k];a=sgn*q[ids,7+i]/RAD
  if a.min()<on-.002 or a.max()>=off:bad[ids]=True;continue
  near.append(dict(pair=k,count=len(ids),angle_min=a.min(),angle_max=a.max(),max_mm=(a.max()-on)*RAD*21.65))
 unknown=t.copy();unknown[:,[2,5,12]]=0.
 if tag!='challenge':
  assert not bad.any() and len(near)==3 and j['getup']
  assert np.max(unknown)<1e-8 and t[:j['rise_start']*20].max()==0.
  assert np.all(z['ok'][round(50*(2+j.get('after',10.5)))-50:round(50*(2+j.get('after',10.5)))])
  assert np.array_equal(z['ctrl'][:j['rise_start']+140],np.load(here/'commands.npz')[j['case']])
 return dict(tag=tag,n=c['count'],settle=j['settle'],contacts=near,other=int(bad.sum()),all_overlaps=c['clashes'],ground=c['min_ground_mm'],peak=np.max(t),head_fall=j['fall']['peak5_head'],head_rise=j['rise']['peak5_head'],neck_ms=int((t[:,5]>.01).sum()),speed=j['rise']['max_speed'],drive=j['rise']['drive_speed'],limit_ms=j['rise']['limit_ms'],outside=c['outside_xml'])
if __name__=='__main__':
 z=[scan(k) for k in [*POSES,'afterwalk','challenge']]
 save(here/'summary.json',z)
 for x in z:print(x['tag'],x['other'],round(x['peak'],3),x['neck_ms'],round(max([k['max_mm']for k in x['contacts']]+[0]),3))
 with (here/'trials.csv').open('w',encoding='utf-8-sig',newline='')as f:
  keys=[k for k in z[0]if k!='contacts'];w=csv.DictWriter(f,keys,extrasaction='ignore');w.writeheader();w.writerows(z)
