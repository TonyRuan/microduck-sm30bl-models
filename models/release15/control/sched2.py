from latest import *
if __name__=='__main__':
 defs=[{5:x,14:y} for x in [.026,.027,.028,.029,.030,.032] for y in [14.7,14.5,14.2]]
 for i,v in enumerate(defs):
  d=read(D/'heading17.json')
  for k,x in v.items():d['parameters'][k]=x
  d['period_s']=d['parameters'][0]
  save(D/f't{i}.json',d)
 with mp.Pool(6) as w:
  jobs=[('balance','t'+str(i),1,-10,.75,0,0)for i in range(len(defs))]
  results=list(w.imap(run,jobs));save(O/'jit.json',results)
  passing=[v['profile'] for v in results if v['stop']=='time']
  jobs=[('balance',p,r,l,.75,0,0)for p in passing for r,l in [(1,10),(.9,5),(1,5),(1,0),(.85,0)]]
  results=list(w.imap(run,jobs));save(O/'other.json',results)
