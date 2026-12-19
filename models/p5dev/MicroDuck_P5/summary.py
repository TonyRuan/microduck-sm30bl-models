from core import *
import csv,hashlib,json
V=D/'verified'
def finish():
 tests={n:read(V/(n+'.json'))for n in ['front_matched','back_matched','front_fixed','back_fixed','front_blind','back_blind','moving_matched','mixed','online','calibrated','refine','unseen','relax']}
 more={x['tag']:x for x in read(D/'retry/results.json')}
 def stat(a):
  return dict(n=len(a),stand=sum(x['getup']for x in a),within=sum(x['within'] for x in a))
 def subset(xs):return [x for x in xs if set(x)&{'lag','g','ratio','mu'}]
 groups={}
 for kind in ['fixed','matched','blind']:
  rows=tests['front_'+kind]+tests['back_'+kind]
  groups[kind]=stat(rows);groups[kind+'_subset']=stat(subset(rows))
  if kind!='fixed':groups['mixed_'+kind]=stat([x for x in tests['mixed']if x['plan']==kind])
 for kind in ('online','calibrated','refine','unseen'):
  data=tests[kind];assert len(data)==(16 if kind=='unseen' else 24)
  groups[kind]=stat(data)
  groups[kind+'_failed']=[r['tag']for r in data if not r['getup']]
  groups[kind+'_cases']={c:stat([x for x in data if x['case']==c])for c in POSES}
 for y in tests['unseen']:
  p=V/(y['tag']+'.json')
  if p.exists():assert read(p)==y
 base=tests['front_matched']+tests['back_matched'];moving=tests['moving_matched']
 for k,rows in [('moving',moving),('main',base)]:
  groups[k]=stat(rows);updated=[more.get(x['tag'],x)for x in rows];groups[k+'_expanded']=stat(updated)
  groups[k+'_failed_after_search']=[r['tag']for r in updated if not r['getup']]
 groups['relax']=stat(tests['relax'])
 groups['mixed_trials']=[dict(case=y,matched=stat([x for x in tests['mixed']if x['case']==y and x['plan']=='matched']),blind=stat([x for x in tests['mixed']if x['case']==y and x['plan']=='blind'])) for y in POSES]
 save(V/'summary.json',groups)
 with (V/'motions.csv').open('w',encoding='utf-8-sig',newline='') as fo:
  w=csv.writer(fo);w.writerow(['记录','状态交接','末秒站稳','接管后稳定时间 s','颈限幅 ms','关节超程 °','最重止挡','止挡峰 N·m','头颈触地峰5ms N','跌倒/静置相交帧','起身及接续相交帧','回放总帧','CAD 最低点 mm','跌倒头颈触地峰5ms N','最大指令阶跃 °'])
  for f in sorted([*V.glob('*.npz'),*(D/'retry').glob('*.npz')]):
   j=read(f.with_suffix('.json'));r=j['rise'];cad=read(f.with_name(f.stem+'_cad.json'));assert hashlib.sha256(f.read_bytes()).hexdigest()==cad['sha256']
   w.writerow([str(f.relative_to(D)),'/'.join(j['route']),j['getup'],j['settle'],r['neck_ms'],round(r['max_deg'],4),r['stop_axis'],round(r['stop_Nm'],4),round(r['peak5_head'],2),cad['fall_overlap'],cad['recovery_overlap'],cad['count'],round(cad['min_ground_mm'],3),round(j['fall']['peak5_head'],2),round(r['max_ctrl_step_deg'],3)])
 with (V/'trials.csv').open('w',encoding='utf-8-sig',newline='')as fo:
  w=csv.writer(fo);w.writerow(['批次','标签','初态','电池 g','摩擦','输出系数','延迟 ms','接管 s','俯仰偏差 °','侧倾偏差 °','站稳','站稳且起身角度及正功速度过关','止挡峰 N·m','角超限 °','颈限幅 ms','预测器'])
  for key,rows in [*tests.items(),('expanded_additional',list(more.values())),('train_retest',[read(V/'left1_edge.json')])]:
   for x in rows:
    r=x['rise'];w.writerow([key,x['tag'],x['case'],x.get('g',235),x.get('mu',.75),x.get('ratio',1),x.get('lag',0),x.get('wait',2),x.get('pitch',0),x.get('roll',0),x['getup'],x['within'],round(r['stop_Nm'],4),round(r['max_deg'],4),r['neck_ms'],x.get('plan')])
 for k,v in groups.items():
  if k!='mixed_trials' and not k.endswith('_cases'):print(k,v)
if __name__=='__main__':finish()
