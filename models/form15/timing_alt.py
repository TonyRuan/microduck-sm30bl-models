from select15 import stress
from rollout15 import *
if __name__=='__main__':
 tags=[]
 for t in [324,328,332,336,340,344,348,352,360,365,370,380,400]:
    p=read(F/'portable/full_control.json')
    p['period_s']=p['parameters'][0]=t*.001
    tag=f't{t}';save(D/'controls'/(tag+'.json'),p);tags.append(tag)
 with mp.Pool(5)as pool:
    records=[]
    for r,lag in [(1,10),(1,0),(.85,0),(1,5),(.9,5)]:
        nxt=[]
        for v in pool.imap(stress,[('simple',pr,r,lag)for pr in tags]):
            print(v['profile'],r,lag,v['seconds'],v['detail'],*[round(v[i],3)for i in ('dx','dy','sat','slip','rms','neck','lift')],flush=True)
            records.append(v)
            if v['seconds']>=20 and v['steps']>=85 and v['dx']>1.3 and abs(v['dy'])<.16 and v['slip']<8 and v['lift']>=4.5:nxt.append(v['profile'])
        tags=nxt
 save(D/'data/simple_period.json',records)
