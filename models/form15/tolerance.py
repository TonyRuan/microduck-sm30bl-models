from select15 import stress
from rollout15 import *
if __name__=='__main__':
    tags=['B0','B2','B3','B4','B5','B6']
    for t in [2,4,5]:
        build('B'+str(t),4,0,0,t,0,0,0,True,False,True)
    with mp.Pool(6)as pool:
        a=[]
        for v in pool.imap(stress,[(k,'r100_0',r,l)for r,l in ((1,10),(1,0),(.85,0),(1,5),(.9,5))for k in tags]):
            print(v['lab'],v['ratio'],v['lag'],v['seconds'],v['detail'],*[round(v[i],3)for i in ('dx','dy','sat','slip','rms','neck')],flush=True)
            a.append(v)
    save(D/'data/tolerance.json',a)
