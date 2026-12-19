"""Make summary metrics from simulation and triangle logs. Missing logs never count as passes."""
from run import *
import csv,hashlib
suites=('nominal_new','old64_new','fresh_old','fresh_new','fresh_single','unseen_old','unseen_new','stalls_single','stalls_new','wide_new','range_new','blind_old','blind_new')
def case_rows(folder,mode):
 suite,version=mode.split('_');rows=[]
 for j in read(folder/'summary.json'):
  tag=j['tag'];p=folder/(tag+'.npz');c=read(folder/(tag+'_cad.json'))
  if p.exists():assert hashlib.sha256(p.read_bytes()).hexdigest()==c['sha256'],str(p)
  assert c['stride']==1 and c['source_count']==c['count']==18500 and j['elapsed']==18.5
  bad=set(c['other_ms']+c['secondary_risk_ms']+c['confirmed_secondary_ms'])
  r=j['rise'];f=j['fall']
  rows.append(dict(suite=suite,policy=version,tag=tag,case=j['case'],stand=int(j['getup']),retry=j['retries'],abort=int(j['aborted']),clear=int(not bad),pass125=int(j['by125']and not any(t<12500 for t in bad)),both=int(j['getup'] and not bad),strict=int(j['within']),extra_ms=c['other'],secondary_ms=len(c['secondary_risk_ms']),first_extra_ms=min(bad,default=''),settle_from_release_s=round(2+j['settle'],2) if j['getup'] else None,
    head_fall_N=f['peak5_head'],head_rise_N=r['peak5_head'],head_full_N=max(r['peak5_head'],f['peak5_head']),ground_fall_N=f['peak5_ground'],ground_rise_N=r['peak5_ground'],stop_fall_Nm=f['stop_Nm'],stop_rise_Nm=r['stop_Nm'],max_deg=r['max_deg'],sat_ms=r['limit_ms'],drive_rad_s=r['drive_speed'],all_rad_s=r['max_speed'],penetration_mm=c['min_ground_mm'],g=j.get('g',235),mu=j.get('mu',.75),lag=j.get('lag',0),ratio=j.get('ratio',1),pitch=j.get('pitch',0),roll=j.get('roll',0),hold_ms=20*j.get('miss',0),events=' '.join(str(v['choice']) for v in j['selection'])))
 if mode!='fresh_single':
  assert [r['tag'] for r in rows]==[j['tag']for j in cases(suite)],mode
 return rows
def group(rows):
 d={k:sum(t[k] for t in rows)for k in ('stand','retry','abort','clear','pass125','both','strict')}
 d['count']=len(rows);d['saved']=sum(t['retry']and t['both'] for t in rows)
 d['cases']={k:sum(t['case']==k and t['both']for t in rows) for k in POSES}
 d['stats']={k:np.percentile([t[k]for t in rows],[50,90,100]).round(4).tolist()for k in ('head_fall_N','head_rise_N','head_full_N','ground_fall_N','ground_rise_N','stop_fall_Nm','stop_rise_Nm','max_deg','sat_ms','all_rad_s','drive_rad_s')}
 d['bad']=[t['tag']for t in rows if not t['clear']];d['not_stable']=[t['tag']for t in rows if not t['stand']]
 return d
def compare(a,b):
 a={x['tag']:x for x in a}
 for v in b:
  u=a[v['tag']]
  for key in ['case','tag','mu','g','lag','ratio','pitch','roll','hold_ms']:assert u[key]==v[key]
 return [sum(a[x['tag']]['both']==i and x['both']==j for x in b)for i,j in [(0,0),(0,1),(1,0),(1,1)]]
def aggregate(root):
 rows={k:case_rows(root/'out'/k,k) for k in suites}
 results={k:group(v) for k,v in rows.items()}
 for k,v in results.items():print(k,*[v[p]for p in ('count','stand','clear','pass125','both','retry','saved','strict')],v['stats']['head_rise_N'],v['stats']['head_fall_N'])
 results['pairs']={k:compare(rows[k+'_old'],rows[k+'_new']) for k in ('fresh','unseen','blind')}
 results['pairs']['stalls']=compare(rows['stalls_single'],rows['stalls_new'])
 results['pairs']['retry']=compare(rows['fresh_single'],[k for k in rows['fresh_new'] if k['retry']])
 save(root/'data/results.json',results)
 with (root/'data/results.csv').open('w',encoding='utf-8-sig',newline='')as f:
  w=csv.DictWriter(f,fieldnames=list(rows['nominal_new'][0]));w.writeheader()
  for t in rows.values():w.writerows(t)
if __name__=='__main__':aggregate(H)
