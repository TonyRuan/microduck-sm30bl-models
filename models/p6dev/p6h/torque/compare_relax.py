import os
from analyze import *
D=Path(__file__).resolve().parent
def report(root,trial,scenarios):
 model=Model(root)
 matches=[]
 for suite in scenarios:
  d0=Path(os.getenv('REFERENCE',D.parent/'raw'))/f'{suite}_new'
  d=trial/'out'/f'{suite}_new'
  if not d.exists():continue
  for j in get(d/'summary.json'):
   tag=j['tag'];s0=get(d0/(tag+'.json'))
   with np.load(d0/(tag+'.npz'))as p0,np.load(d/(tag+'.npz'))as p:
    ph=p['phase'];abort=np.flatnonzero(np.char.endswith(ph,'reject'))
    if len(abort)==0:continue
    t=20*abort[0]
    qerr=abs(p['qpos'][:t]-p0['qpos'][:t]).max();assert qerr<1e-9,(tag,qerr)
    q=dict(suite=suite,tag=tag,t=int(t),reject_ms=int(len(ph)*20-t),err=float(qerr))
    for key,st,z,dir0 in [('before',s0,p0,d0),('after',j,p,d)]:
     tau,raw,limit,sat,cap,v,end,diag=model.calc(st,z)
     assert end==t
     touch=z['touch'][t:,2]
     hit=np.max(np.convolve(touch,np.full(5,.2),'valid'))
     neck=tau[t:,5];mm=min(1000,len(neck))
     peak=np.sqrt((tau[-mm:]**2).mean(axis=0))
     cf=dir0/(tag+'_cad.json')
     other=None
     if cf.is_file():
      c=get(cf);other=len([v0 for v0 in set(c['other_ms']+c['secondary_risk_ms']+c['confirmed_secondary_ms'])if v0>=t])
     q[key]=dict(success=bool(st['getup']),limit_ms=int(sat[t:].any(1).sum()),neck_sat_ms=int(sat[t:,5].sum()),neck_rms=np.sqrt((neck**2).mean()),neck_end=np.sqrt((neck[-mm:]**2).mean()),peak_end=peak.max(),max_axis=model.names[peak.argmax()],stop_Nm=float(z['stop'][t:].max()),peak5_head=hit,peak5_ground=float(np.convolve(z['touch'][t:].sum(1),np.full(5,.2),'valid').max()),other_ms=other)
    matches.append(q)
  for rec in matches:
   if rec['suite']!=suite: continue
   desc=[rec['tag'],rec['reject_ms']]
   for c in ('before','after'):
    a=rec[c];desc.extend([a['limit_ms'],a['neck_sat_ms'],round(a['peak_end'],3),round(a['peak5_head'],1),round(a['stop_Nm'],2),a['other_ms']])
   print(*desc)
  for c in ['before','after']:
   xx=[rec[c]for rec in matches if rec['suite']==suite]
   if xx:print(suite,c,len(xx),sum(a['limit_ms'] for a in xx),sum(a['neck_sat_ms'] for a in xx),max(a['peak_end']for a in xx),max(a['peak5_head']for a in xx),max(a['peak5_ground']for a in xx),sum((a['other_ms']or 0)>0 for a in xx))
 dump(trial/'relief_summary.json',matches)
if __name__=='__main__':
 report(D.parent/'P6H_Sim',D/sys.argv[1],sys.argv[2:]or['nominal'])
