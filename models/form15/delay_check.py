from select15 import stress
from rollout15 import *
def assess():
 tags=['B0','simple']
 for i in [1,2,4,5,6,7,8,9,10]:
    tag=f'final{i}'
    build(tag,4,0,0,i,0,0,0,True,False,2)
    tags.append(tag)
 with mp.Pool(5)as pool:
    a=[]
    for r,lag in [(1,10),(1,0),(.85,0),(1,5),(.9,5)]:
        nxt=[]
        for v in pool.imap(stress,[(k,'r100_0',r,lag)for k in tags]):
            print(v['lab'],r,lag,v['seconds'],v['detail'],*[round(v[i],3)for i in ('dx','dy','sat','slip','rms','neck')],flush=True)
            a.append(v)
            if v['seconds']>=20 and v['steps']>=100 and v['dx']>1.45 and abs(v['dy'])<.16 and v['slip']<7:nxt.append(v['lab'])
        tags=nxt
 save(D/'data/simple_timing.json',a)
if __name__=='__main__':assess()
