from select15 import stress,mp,save,D
if __name__=='__main__':
 with mp.Pool(6)as p:
    profiles=['r78_0','r84_0','r90_0','r95_0','r104_0','r109_0','r90_-35','r95_-35','r100_-35','r95_35','r100_35','r104_35']
    results=[]
    for r,l in [(1,10),(1,0),(.85,0),(1,5),(.9,5)]:
        now=[]
        for a in p.imap(stress,[('simple',pr,r,l)for pr in profiles]):
            print(a['profile'],r,l,a['seconds'],a['detail'],*[round(a[k],3)for k in ['dx','dy','sat','rms','slip','lift']],flush=True)
            results.append(a)
            if a['seconds']==20 and a['steps']>=100 and a['dx']>=1.48 and abs(a['dy'])<.18 and a['lift']>=5:now.append(a['profile'])
        profiles=now
    save(D/'data/latency.json',results)
