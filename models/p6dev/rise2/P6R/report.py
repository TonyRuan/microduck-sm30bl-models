from run import *
import hashlib,csv,collections
def check(tag,suite):
 p=H/'out'/suite
 f=p/(tag+'.npz');c=read(p/(tag+'_cad.json'));j=read(p/(tag+'.json'))
 if f.exists():assert hashlib.sha256(f.read_bytes()).hexdigest()==c['sha256']
 assert c['count']==12500 and c['stride']==1 and c['source_count']==12500
 clean=not c['other'] and not c['secondary_risk_ms']
 r=j['rise'];over=r['max_deg'];name=j['case']
 return dict(tag=tag,case=name,suite=suite,stand=int(j['getup']),clean=int(clean),both=int(clean and j['getup']),abort=int(j['aborted']),extra_ms=c['other'],secondary_ms=len(c['secondary_risk_ms']),strict=int(j['within']),settle_s=j['settle'],peak5_N=r['peak5_head'],fall5_N=j['fall']['peak5_head'],peak_stop_Nm=r['stop_Nm'],max_rad_s=r['max_speed'],drive_rad_s=r['drive_speed'],over_deg=over,sat_ms=r['limit_ms'],ground_mm=c['min_ground_mm'],battery_g=j.get('g',235),mu=j.get('mu',.75),lag_ms=j.get('lag',0),torque_ratio=j.get('ratio',1),pitch=j.get('pitch',0),roll=j.get('roll',0))
def summary(rows):
 z={k:sum(t[k]for t in rows)for k in ['stand','clean','both','abort','strict']};z['count']=len(rows)
 z['stats']={k:np.percentile([t[k]for t in rows],[50,90,100])for k in ['peak5_N','peak_stop_Nm','fall5_N','max_rad_s','sat_ms','extra_ms','over_deg']}
 z['cases']={c:{k:sum(t[k]for t in rows if t['case']==c) for k in ['stand','both','clean','abort']}for c in POSES}
 z['extra']=sum(t['extra_ms']>0 for t in rows);z['secondary']=sum(t['secondary_ms']>0 for t in rows)
 return z
if __name__=='__main__':
 tables={};metrics={}
 for suite in ('nominal_new','paired_old','paired_new'):
  rows=[check(k['tag'],suite)for k in cases(suite.split('_')[0])];tables[suite]=rows;metrics[suite]=summary(rows)
 a=tables['paired_old'];b=tables['paired_new'];out=H/'data'
 for k in ['stand','both']:
  metrics[k+'_pairs']=dict(collections.Counter(str(x[k])+str(y[k])for x,y in zip(a,b)))
 for u,v in zip(a,b):
  for key in ('tag','pitch','roll','mu','battery_g','lag_ms','torque_ratio'):assert u[key]==v[key]
 save(out/'results.json',metrics)
 with (out/'results.csv').open('w',encoding='utf-8-sig',newline='')as f:
  w=csv.DictWriter(f,fieldnames=list(a[0]));w.writeheader()
  for rows in tables.values():w.writerows(rows)
 for k,x in metrics.items():
  if 'stats' in x:print(k,x['stand'],x['both'],x['extra'],x['secondary'],x['strict'],x['abort'],[x['cases'][n]['both']for n in POSES],np.round(x['stats']['peak_stop_Nm'],2))
  else:print(k,x)
