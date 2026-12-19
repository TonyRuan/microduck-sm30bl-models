"""P6 torque audit. Read-only wrt trajectory files. Tested on 1kHz implicitfast; no simulator imports."""
from __future__ import annotations
import argparse,csv,json,hashlib,sys
import xml.etree.ElementTree as ET
from pathlib import Path
import numpy as np
RATED=0.980665
SPEED=73.*np.pi/30.
EPS=1e-6
zh=dict(zip('left_hip_yaw left_hip_roll left_hip_pitch left_knee left_ankle neck_pitch head_pitch head_yaw head_roll mouth right_hip_yaw right_hip_roll right_hip_pitch right_knee right_ankle'.split(),'左髋偏航 左髋横滚 左髋俯仰 左膝 左踝 颈俯仰 头俯仰 头偏航 头横滚 鸭嘴 右髋偏航 右髋横滚 右髋俯仰 右膝 右踝'.split()))
poses=dict(zip('ff fb prone back fl fr left right'.split(),'前倾 后倾 俯卧 仰卧 左斜 右斜 左侧 右侧'.split()))
get=lambda p:json.loads(p.read_text())
def digest(p):
 return hashlib.sha256(p.read_bytes()).hexdigest()
def writecsv(p,records):
 if not records:return
 with p.open('w',encoding='utf-8-sig',newline='')as f:
  w=csv.DictWriter(f,fieldnames=list(records[0]));w.writeheader()
  for row in records:w.writerow({k:round(v,9)if isinstance(v,float)else v for k,v in row.items()})
def dump(p,d):
 p.write_text(json.dumps(d,ensure_ascii=False,allow_nan=False,indent=2,default=lambda a:a.tolist() if hasattr(a,'tolist')else str(a))+'\n')
def longest(hit):
 i=np.flatnonzero(np.diff(np.r_[False,hit,False]))
 return int(np.max(i[1::2]-i[::2],initial=0))
def windows(ms):
 z=np.concatenate([np.zeros((1,ms.shape[1])),np.cumsum(ms*ms,axis=0)])
 assert len(ms)>=1000
 return np.sqrt(np.maximum(0,(z[1000:]-z[:-1000])/1000))
class Model:
 def __init__(self,s):
  self.base=Path(s).resolve();self.logdir=self.base/'out';self.xml=self.base/'P6/simulation/seat.xml'
  tree=ET.parse(self.xml)
  h=tree.find('option');assert float(h.attrib['timestep'])==.001 and h.attrib['integrator']=='implicitfast'
  actuators=[a for a in tree.find('actuator')]
  self.kp,self.kv=[np.array([float(a.get(k))for a in actuators])for k in ['kp','kv']]
  self.names=[a.get('name')for a in actuators];assert self.names==list(zh),self.names
  for x in actuators:
   assert x.tag=='position' and x.get('joint')==x.get('name') and x.get('gear','1')=='1'
   assert np.allclose(np.fromstring(x.get('forcerange'),sep=' '),[-RATED,RATED])
  self.low,self.high=np.array([np.fromstring(a.get('ctrlrange'),sep=' ')for a in actuators]).T
  key=tree.find('keyframe/key')
  self.u0=np.fromstring(key.get('ctrl'),sep=' ')
  assert np.all(np.fromstring(key.get('qvel','0'),sep=' ')==0)
 def calc(self,scenario,npz):
  q0=npz['q0'];q=np.vstack([q0[None,7:],npz['qpos'][:-1,7:]])
  u=np.repeat(npz['ctrl'],20,axis=0);lag=int(scenario.get('lag',0));assert 0<=lag<20 and len(q)==len(u)==18500
  if lag:u=np.vstack([np.tile(self.u0,(lag,1)),u[:-lag]])
  estvel=np.vstack([np.zeros((1,q.shape[1])),np.diff(q,axis=0)*1000])
  direct='vel'in npz.files and 'torque'in npz.files
  v=npz['vel']if direct else estvel
  dv=np.max(abs(estvel-v));assert dv<5e-4,dv
  raw=(np.clip(u,self.low,self.high)-q)*self.kp-v*self.kv
  cap=RATED*min(1.,float(scenario.get('ratio',1.)))
  dyn=RATED*np.clip((1.-np.sign(raw)*v/SPEED)*3.,1.e-4,1.)
  limit=np.minimum(cap,dyn);recon=raw.clip(-limit,limit)
  tau=npz['torque']if direct else recon
  de=np.max(abs(recon-tau));assert de<5e-6,(scenario['tag'],de)
  sat=abs(tau)>limit-EPS
  for stage,sel in [('fall',slice(0,2000)),('rise',slice(2000,None))]:
   assert np.array_equal(sat[sel].sum(0),scenario[stage]['motor_ms']),(scenario['tag'],stage)
   assert sat[sel].any(1).sum()==scenario[stage]['limit_ms']
   assert abs(np.sqrt(np.mean(tau[sel]**2,0)).max()-scenario[stage]['rms_torque'])<5e-7
  # First non-fall to end of final active attempt. Keep any rest/prior missed attempts.
  stages=npz['phase'].astype(str)
  terminal=np.array([a.removeprefix('retry_') in ('hold','reject','relax','abort','safe','release','unload','passive') for a in stages])
  active=int(max(100,np.flatnonzero(~terminal)[-1]+1 if np.any(~terminal) else 100)*20)
  return tau,raw,limit,sat,cap,v,active,dict(direct=direct,vel_error=dv,force_error=de)
def analyze(model,suite,subdir):
 base=model.logdir/(suite+'_'+subdir);list0=get(base/'summary.json')
 assert len(list0)==len({j['tag']for j in list0})
 records=[];axrows=[];cmp=[];arr=[];diagnostics=[]
 for j in list0:
  p=base/(j['tag']+'.npz')
  with np.load(p,allow_pickle=False)as npz:
   tau,raw,limit,sat,cap,v,end,diag=model.calc(j,npz)
   ph=npz['phase'].astype(str);ph=np.repeat(ph,20)
  diagnostics.append(dict(case=j['tag'],**diag))
  start=2000;finish=len(tau)
  # Count all attempts. Isolate the first attempt and terminal commands after a failed attempt.
  stages=ph[::20][100:]
  first=next((2000+i*20 for i,n in enumerate(stages)if n.startswith('retry_')or n in ('rest','hold','reject','relax','abort','safe','release','unload','passive')),end)
  intervals=[('fall',0,start),('rise',start,finish),('first',start,min(first,end)),('active',start,end),('last',finish-1000,finish)]
  if not j['getup'] and end<finish:intervals.append(('postfail',end,finish))
  for stage,lo,hi in intervals:
   if hi<=lo:continue
   sl=slice(lo,hi);ms=hi-lo
   T,Q,L,S,V=abs(tau[sl]),abs(raw[sl]),limit[sl],sat[sl],v[sl]
   cap_sat=S&(L>=cap-1.e-9);speed_sat=S&~cap_sat
   clipped=(Q-T)>EPS
   rms=np.sqrt(np.mean(T*T,axis=0))
   if ms>=1000:
    w=windows(T);wsec=w.max(axis=0);wi=w.argmax(axis=0)
   else:wsec=np.zeros(15);wi=np.zeros(15,dtype=int)
   a=int(rms.argmax());b=int(wsec.argmax());c=int(S.sum(0).argmax())
   common=dict(suite=suite,case=j['case'],tag=j['tag'],stage=stage,getup=int(j['getup']),retry=j['retries'],within=int(j['within']),duration_ms=ms,cap_Nm=cap)
   rise_record=dict(**common,peak_actual_Nm=float(T.max()),peak_request_Nm=float(Q.max()),rms_axis=model.names[a],max_rms_Nm=rms[a],rms_margin_percent=100*(1-rms[a]/cap),rms1_axis=model.names[b] if ms>=1000 else '',max_rms1_Nm=wsec[b]if ms>=1000 else None,rms1_margin_percent=100*(1-wsec[b]/cap)if ms>=1000 else None,rms1_start_s=(wi[b]+lo)/1000 if ms>=1000 else None,
   max_sat_axis=model.names[c],max_sat_ms=int(S[:,c].sum()),any_sat_ms=int(S.any(1).sum()),any_sat_percent=float(S.any(1).mean()*100),any_cap_sat_ms=int(cap_sat.any(1).sum()),any_speed_sat_ms=int(speed_sat.any(1).sum()),any_clipped_ms=int(clipped.any(1).sum()),peak_stop_Nm=j[stage]['stop_Nm'] if stage in ('fall','rise') else None,head5_N=j[stage]['peak5_head'] if stage in ('fall','rise') else None)
   records.append(rise_record)
   for i,axis in enumerate(model.names):
    hit=S[:,i];tt=int(Q[:,i].argmax())
    row=dict(**common,axis=axis,axis_cn=zh[axis],peak_actual_Nm=T[:,i].max(),peak_request_Nm=Q[tt,i],raw_peak_s=(lo+tt)/1000,raw_peak_phase=ph[lo+tt],rms_Nm=rms[i],rms_margin_percent=100*(1-rms[i]/cap),rms1_Nm=wsec[i]if ms>=1000 else None,rms1_margin_percent=100*(1-wsec[i]/cap)if ms>=1000 else None,rms1_start_s=(wi[i]+lo)/1000 if ms>=1000 else None,sat_ms=int(hit.sum()),sat_percent=100*hit.mean(),longest_sat_ms=longest(hit),cap_sat_ms=int(cap_sat[:,i].sum()),speed_sat_ms=int(speed_sat[:,i].sum()),near_stall_ms=int(((T[:,i]>=.95*cap)&(abs(V[:,i])<.1*SPEED)).sum()),clipped_ms=int(clipped[:,i].sum()),pos_work_J=np.maximum(tau[sl,i]*V[:,i],0).sum()*.001,peak_vel_rad_s=abs(V[:,i]).max())
    axrows.append(row)
   if stage=='rise' and suite=='nominal':
    stride=10;n=ms//stride
    arr.append(dict(tag=j['tag'],control_phase=ph[sl][::stride].tolist(),rms10=np.sqrt(np.mean(T.reshape(n,stride,15)**2,axis=1)).astype('f'),sat10=S.reshape(n,stride,15).sum(axis=1).astype('uint8')))
 num=len(list0)
 stats=dict(n=num,success=sum(int(j['getup'])for j in list0),strict=sum(int(j['within'])for j in list0),max_velocity_error=float(max(v['vel_error']for v in diagnostics)),max_torque_error=float(max(v['force_error']for v in diagnostics)),logged=sum(v['direct']for v in diagnostics))
 for stage in ['fall','rise','first','active','postfail','last']:
  rr=[r for r in records if r['stage']==stage];aa=[r for r in axrows if r['stage']==stage]
  ss=dict(n=len(rr),total_ms=sum(v['duration_ms']for v in rr))
  if not rr:stats[stage]=ss;continue
  for key in ['any_sat_ms','any_cap_sat_ms','any_speed_sat_ms','any_clipped_ms']:
   d=sum(r[key]for r in rr)
   ss[key]=d;ss[key.replace('_ms','_pct')]=100*d/ss['total_ms']
  ss['by_axis']={}
  for axis in model.names:
   a=[v for v in aa if v['axis']==axis];n1=[v for v in a if v['rms1_Nm']is not None]
   entry={k:sum(v[k]for v in a)for k in ['sat_ms','cap_sat_ms','speed_sat_ms','near_stall_ms','clipped_ms','pos_work_J']}
   entry['pct']=100*entry['sat_ms']/ss['total_ms']
   entry['pooled_rms_Nm']=float(np.sqrt(sum(v['rms_Nm']**2*v['duration_ms'] for v in a)/ss['total_ms']))
   for k in ['rms_Nm','rms1_Nm','peak_actual_Nm','peak_request_Nm','longest_sat_ms']:
    rows=n1 if k=='rms1_Nm'else a
    if not rows:continue
    winner=max(rows,key=lambda r:r[k]);entry['max_'+k]=winner[k];entry[k+'_tag']=winner['tag']
   ss['by_axis'][axis]=entry
  for k in ['rms_Nm','rms1_Nm','longest_sat_ms','peak_actual_Nm','peak_request_Nm','sat_ms']:
   rows=[r for r in aa if r[k] is not None]
   if rows:
    row=max(rows,key=lambda r:r[k]);ss['max_'+k]=[row[k],row['axis'],row['tag']]
  stats[stage]=ss
 return stats,records,axrows,diagnostics,arr
def counts(model,suite,subdir):
 folder=model.logdir/(suite+'_'+subdir);data=get(folder/'summary.json')
 groups={}
 for j in data:
  k=str(round(j.get('ratio',1.)*100)) if suite in ('derate','fine') else suite
  g=groups.setdefault(k,dict(n=0,success=0,cad_pass=0,both=0,checked=0,strict=0,retry=0,head_max_N=0.,failed=[],contact_bad=[]))
  tag=j['tag'];g['n']+=1;g['success']+=int(j['getup']);g['retry']+=int(j['retries']>0)
  g['strict']+=int(j['within']);g['head_max_N']=max(g['head_max_N'],j['rise']['peak5_head'])
  if not j['getup']:g['failed'].append(tag)
  path=folder/(tag+'_cad.json')
  if not path.exists():continue
  c=get(path)
  assert c['sha256']==digest(folder/(tag+'.npz')),tag
  if c['stride']!=1 or c['source_count']!=18500 or c['count']!=18500:continue
  g['checked']+=1
  ok=not(c['other_ms'] or c['secondary_risk_ms']or c['confirmed_secondary_ms'])
  if ok:g['cad_pass']+=1;g['both']+=int(j['getup'])
  else:g['contact_bad'].append(tag)
 return groups
def summary(out,stats,baseline):
 def period(s,label,stage):
  a=s[stage]
  if not a['n']:return
  v,n,t=a['max_rms_Nm'];r,u,q=a.get('max_rms1_Nm',[None,None,None]);ms,w,m=a['max_longest_sat_ms']
  one=f'{zh[u]} {r:.3f}' if u else '不足 1 秒'
  return f"| {label} | {a['total_ms']/1000:.2f} | {a['any_sat_pct']:.2f}% | {zh[n]} {v:.3f} | {one} | {zh[w] if ms else ''} {ms} |"
 z=['# SM30BL 跌倒起身扭矩复核','','单次仿真 18.5 秒，按 1 ms 读取 15 轴。各轴独立计算，不将不同时刻或不同关节的峰值相加。以下标称结果保留所有尝试。','']
 if 'nominal'in stats:
  s=stats['nominal'];active=s['active'];z+=['## 标称整组','','| 时段 | 合计秒 | 至少一轴触限 | 单轴单次最重 RMS，N·m | 最重 1 秒 RMS，N·m | 最长连续触限，ms |','|---|---:|---:|---:|---:|---:|']
  for stage,name in [('fall','落地 0–2 s'),('rise','全恢复 2–18.5 s'),('first','首次起身尝试'),('active','尝试含重试'),('postfail','失败后末段'),('last','末 1 s')]:
   if baseline:z.append(period(baseline,'基准 · '+name,stage))
   z.append(period(s,'本版 · '+name,stage))
  z+=['','全恢复含保持和终止状态，所有失败均计入。首次尝试从第 2 秒截至首次等待重试、终止或站立保持前。尝试含重试亦从第 2 秒起，含翻身、失手等待与重试，截到最后保持或终止前。失败后末段只看未站稳案例此后的剩余时间。各时间窗存在重叠，按实际时长加权。','']
  z+=['## 标称起身尝试分轴（含重试）','','| 轴 | 触限时间占比 | 连续最长 ms | 跨姿态合并 RMS | 最差单次 RMS | 最重 1 秒 RMS | 该秒距模型上限 | 最重 1 秒来源 |','|---|---:|---:|---:|---:|---:|---:|---|']
  for axis,v in sorted(active['by_axis'].items(),key=lambda kv:-kv[1]['pct']):
   if 'max_rms1_Nm' not in v:continue
   w=v['max_rms1_Nm'];z+=[f"| {zh[axis]} | {v['pct']:.2f}% | {v['max_longest_sat_ms']} | {v['pooled_rms_Nm']:.3f} | {v['max_rms_Nm']:.3f} | {w:.3f} | {max(0,1-w/RATED)*100:.1f}% | {poses.get(v['rms1_Nm_tag'],v['rms1_Nm_tag'])} |"]
  g=s['groups']['nominal']
  if 'eligible' in g:
   e=g['eligible'].get('active')
   if e:
    z+=['',f"同时满足末秒站稳和全程几何复核的 {e['count']} 条标称轨迹中，尝试阶段任一轴合计触限占 {e['any_sat_pct']:.2f}%。颈俯仰触限占 {e['by_axis']['neck_pitch']['pct']:.2f}%，最长连续 {e['by_axis']['neck_pitch']['longest_sat_ms']} ms。统计不包含失败或几何未通过的数据。"]
  z+=['','## 标称逐条尝试与失败后负担','','每行记录一次试验。毫秒数均为至少一轴触限的时间并集。失败后连续触限取末段最久的单轴。','','| 姿态 | 结果 | 首次总长 ms | 首次触限 ms | 含重试触限 ms | 失败后触限 ms | 失败后最长单轴连续 ms | 全恢复触限 ms |','|---|---|---:|---:|---:|---:|---|---:|']
  rawrows=list(csv.DictReader((out/'cases.csv').open(encoding='utf-8-sig')))
  data={(q['case'],q['stage']):q for q in rawrows if q['suite']=='nominal'}
  failed=[q for q in csv.DictReader((out/'axes.csv').open(encoding='utf-8-sig'))if q['suite']=='nominal'and q['stage']=='postfail']
  for name,label in poses.items():
   if (name,'rise')not in data:continue
   a=data[name,'rise'];b=data.get((name,'first'),{});c=data.get((name,'active'),{});d=data.get((name,'postfail'),{})
   m=max((q for q in failed if q['case']==name),key=lambda q:int(q['longest_sat_ms']),default=None)
   ms=(m['axis_cn']+' '+m['longest_sat_ms']) if m and int(m['longest_sat_ms']) else '—'
   pick=('重试后站稳' if int(a['retry']) else '站稳')if int(a['getup'])else '失败'
   z+=[f"| {label} | {pick} | {b.get('duration_ms',0)} | {b.get('any_sat_ms',0)} | {c.get('any_sat_ms',0)} | {d.get('any_sat_ms','—')} | {ms} | {a['any_sat_ms']} |"]
  z+=['','扭矩单位 N·m。合并值按有效样本数加权。最重 1 秒为每条记录内部连续 1000 个物理步的均方根峰值。分轴表中的模型标称差值按 0.980665 N·m 计算。','']
 z+=['## 任务级验证','','| 组别 | 末秒站稳并曾倒地 | 再加整段几何通过 | 严格角度和速度通过 | 涉及重试的案例 |','|---|---:|---:|---:|---:|']
 for s,st in stats.items():
  for k,d in st['groups'].items():
   n=d['n'];cc=str(d['both'])+'/'+str(n)if d['checked']==n else '未完整核验'
   label={'nominal':'标称','blind':'常规扰动','range':'扩展扰动'}.get(s,'统一限扭 '+k+'%')
   z+=[f"| {label} | {d['success']}/{n} | {cc} | {d['strict']}/{n} | {d['retry']}/{n} |"]
 z+=['','统一限扭组固定标称释放姿态、控制策略、空载速度、摩擦、质量和延迟，仅降低每轴扭矩上限。反馈控制可改变动作分支。不同限幅下的成功数可能不单调，不能按通过的一档倒推统一余量。几何未过的轨迹中，发生相交后的力值仅用于诊断。严格判据另要求恢复阶段角度越界不大于 0.01°、主动转速不超空载速度。','',
 '## 统计口径','',
 '- 模型按 SM-30BL-C001 A/2 的 12 V 参数设定，模型标称 10 kgf·cm 即 0.980665 N·m，空载 73 rpm。限幅采用项目 core.limit 的近似曲线，沿驱动方向超过空载速度的约三分之二后，线性减小可用扭矩。制动仍受模型标称上限约束。堵转扭矩没有作为可持续输出。实物版本、供电压降、反驱、发热和实际速度曲线均未标定。',
 '- 动态限幅取该毫秒步开始时速度与输出扭矩方向。速度包络为 0.980665 × clip(3 × (1 − sgn(τ) × ω / 7.64454), 0.0001, 1)，再与 0.980665 × 试验比例取小值。距上限小于 10⁻⁶ N·m 记触限，与运行程序相同。分轴的模型标称限幅和速度限幅互斥。跨轴按触限时间并集统计。',
 '- torque 和 vel 为限幅后扭矩与积分前速度。旧包缺少它们时，利用 implicitfast 的单自由度关节步进关系、零初速和控制延迟还原。按 kp 和 kv 计算 PD 请求，限幅后核对实测仿真输出、逐轴触限毫秒和峰值 RMS。原始请求包含位置误差与碰撞瞬态，不代表动作所需逆动力学扭矩。',
 '- 一秒 RMS、限幅比例和低速高扭矩持续时间用来筛查负担，不能直接等同于实机热裕量。低速高扭矩定义为实际扭矩达到本次限值 95%，速度低于空载的 10%。机械止挡反力单列，不叠加给舵机。','',
 '详细数据见 [分轴表](axes.csv)、[分场景表](cases.csv)、[统计](summary.json) 与 [逐条核验](checks.csv)。']
 (out/'README.md').write_text('\n'.join(q for q in z if q is not None)+'\n')
def phase_table(model,version,out):
 base=model.logdir/('nominal_'+version);table={};limit_names={'left':'侧翻准备','right':'侧翻准备','roll':'翻至俯卧','rise':'俯卧撑起','rest':'等待重试','unload_press':'卸载','hold':'中间保持','reject':'中断'}
 for j in get(base/'summary.json'):
  with np.load(base/(j['tag']+'.npz'),allow_pickle=False)as npz:
   tau,raw,L,S,cap,v,end,diag=model.calc(j,npz)
   ph=np.repeat([x.removeprefix('retry_') for x in npz['phase']],20)
  indices=np.arange(2000,end)
  for name in np.unique(ph[indices]):
   ii=indices[ph[indices]==name];part=limit_names.get(name,name)
   for i,ax in enumerate(model.names):
    r=table.setdefault((part,ax),dict(phase=part,axis=ax,axis_cn=zh[ax],duration_ms=0,sat_ms=0,cap_sat_ms=0,speed_sat_ms=0,slow_cap_ms=0))
    hits=S[ii,i];flat=hits&(L[ii,i]>=cap-1e-9)
    r['duration_ms']+=len(ii);r['sat_ms']+=int(hits.sum());r['cap_sat_ms']+=int(flat.sum());r['speed_sat_ms']+=int(hits.sum()-flat.sum());r['slow_cap_ms']+=int((flat&(abs(v[ii,i])<.1*SPEED)).sum())
 for row in table.values():row['sat_pct']=100*row['sat_ms']/row['duration_ms']
 writecsv(out/'phase.csv',list(table.values()))
 lines=['','## 标称起身按控制阶段分解','','| 阶段 | 合计秒 | 颈俯仰触限秒 | 其中低速且达到模型标称的秒数 | 头俯仰触限秒 | 左膝触限秒 | 右膝触限秒 |','|---|---:|---:|---:|---:|---:|---:|']
 for part in dict.fromkeys(k[0]for k in table):
  r=table[part,'neck_pitch']
  vals=[r['duration_ms'],r['sat_ms'],r['slow_cap_ms']]+[table[part,ax]['sat_ms'] for ax in ('head_pitch','left_knee','right_knee')]
  lines.append('| '+part+' | '+' | '.join(f'{v/1000:.3f}' for v in vals)+' |')
 lines+=['','阶段按控制器的实际指令标记汇总，同一时刻可能多轴同时触限。低速指转速幅值低于空载的 10%，对应约 7.3 rpm。该列只统计颈俯仰在此速度下达到模型标称上限的时间。[分阶段记录](phase.csv)']
 with (out/'README.md').open('a')as f:f.write('\n'.join(lines)+'\n')

def main():
 p=argparse.ArgumentParser(description=__doc__)
 p.add_argument('sim',type=Path);p.add_argument('--out',type=Path);p.add_argument('--suites',nargs='+',default=['nominal'])
 p.add_argument('--logs',type=Path,help='Alternate directory containing nominal_new etc.');p.add_argument('--baseline',type=Path);p.add_argument('--version',default='new')
 args=p.parse_args();model=Model(args.sim);out=args.out or model.base/'torque';out.mkdir(parents=True,exist_ok=True)
 if args.logs:model.logdir=args.logs.resolve()
 stats={};tests=[];axes=[];diags=[];b=None
 for suite in args.suites:
  s,r,a,d,arr=analyze(model,suite,args.version);stats[suite]=s
  s['groups']=counts(model,suite,args.version)
  for group,results in s['groups'].items():
   complete=results['checked']==results['n'];fail=set(results['contact_bad'])
   def mark(t):
    if suite in ('derate','fine') and str(round(100*t['cap_Nm']/RATED))!=group:return False
    t['cad_pass']=int(t['tag'] not in fail) if complete else None
    t['stand_and_cad']=int(t['getup'] and t['cad_pass']) if complete else None
    return bool(t['stand_and_cad'])
   eligible=[t for t in r if mark(t)]
   eligible_axes=[t for t in a if mark(t)]
   if complete:
    results['eligible']={}
    for stage in ('fall','first','active','rise','last'):
     valid=[t for t in eligible if t['stage']==stage]
     sec=[t for t in eligible_axes if t['stage']==stage]
     if not valid:continue
     N=sum(t['duration_ms']for t in valid);sat=sum(t['any_sat_ms']for t in valid)
     aim=dict(count=len(valid),total_ms=N,any_sat_ms=sat,any_sat_pct=100*sat/N,by_axis={})
     for ax in model.names:
      tab=[t for t in sec if t['axis']==ax]
      aim['by_axis'][ax]=dict(pct=sum(t['sat_ms']for t in tab)*100/N,peak1_RMS_Nm=max((t['rms1_Nm']for t in tab if t['rms1_Nm']is not None),default=None),peak_RMS_Nm=max(t['rms_Nm']for t in tab),longest_sat_ms=max(t['longest_sat_ms']for t in tab))
     results['eligible'][stage]=aim
  tests+=r;axes+=a;diags.extend([dict(suite=suite,**i)for i in d])
  print(suite,s['n'],'active saturation',round(s['active'].get('any_sat_pct',0.),3),'%','RMS',s['active'].get('max_rms_Nm'),'worst 1s',s['active'].get('max_rms1_Nm'),flush=True)
  if arr:
   values={}
   for item in arr:
    for nm in ['rms10','sat10','control_phase']:
     values[item['tag']+'_'+nm]=item[nm]
   np.savez_compressed(out/'nominal_10ms.npz',**values)
 if args.baseline:
  reference=Model(args.baseline)
  b,r,a,d,arr=analyze(reference,'nominal','new')
  assert {x['tag']for x in tests if x['suite']=='nominal'}=={x['tag']for x in r}
  writecsv(out/'baseline_cases.csv',r);writecsv(out/'baseline_axes.csv',a)
  dump(out/'baseline.json',dict(**b,xml_sha256=digest(reference.xml),checks=d))
 writecsv(out/'axes.csv',axes);writecsv(out/'cases.csv',tests);writecsv(out/'checks.csv',diags)
 dump(out/'summary.json',stats);dump(out/'model.json',dict(xml_sha256=digest(model.xml),rated_Nm=RATED,no_load_rad_s=SPEED,names=model.names))
 summary(out,stats,b)
 if "nominal"in stats:phase_table(model,args.version,out)
if __name__=='__main__':main()
