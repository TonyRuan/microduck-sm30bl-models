from latest import *
if __name__=='__main__':
 defs=[{5:.024},{5:.026},{5:.024,19:.027},{19:.026},{19:.028},{19:.023},{0:.36},{0:.35,19:.04},{5:.023},{6:.25},{2:5.7},{9:1.25},{0:.36,5:.026},{0:.34,19:.024},{5:.024,30:.14},{4:.26},{0:.34,5:.025},{14:14}]
 for i,v in enumerate(defs):
  d=read(D/'heading17.json')
  for k,x in v.items():d['parameters'][k]=x
  d['period_s']=d['parameters'][0]
  save(D/f'z{i}.json',d)
 with mp.Pool(6) as w:
  jobs=[('balance','z'+str(i),1,-10,.75,0,0)for i in range(len(defs))]
  results=list(w.imap(run,jobs));save(O/'jit.json',results)
  passing=[v['profile'] for v in results if v['stop']=='time']
  jobs=[('balance',p,r,l,.75,0,0)for p in passing for r,l in [(1,10),(.9,5),(1,5),(1,0),(.85,0)]]
  results=list(w.imap(run,jobs));save(O/'other.json',results)
