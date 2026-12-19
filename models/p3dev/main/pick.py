from init import *
sys.path.insert(0,str(S))
from bench import trial
from multiprocessing import Pool
def name(i):return 'fit%02d'%i
if __name__=='__main__':
 arr=read(D/'regular_estimated.json')
 candidates=[];cfg=read(S/'p2.json')
 for j in sorted([i for i in arr if i['gen']>=8],key=lambda z:z['score']):
  if j['params']not in candidates:candidates.append(j['params'])
  if len(candidates)>=7:break
 for i,x in enumerate(candidates):
  cfg.update(parameters=x,runup_s=x[1],source='P3 340ms feedback search')
  write(S/(name(i)+'.json'),cfg)
 jobs=[('balance',k,20,z)for z in [{},{'lag':-10,'seed':8785},{'lag':10},{'lag':5},{'ratio':.85}]for k in ['p2']+[name(j) for j in range(len(candidates))]]
 with Pool(5)as w:
  out=[]
  for a in w.imap(trial,jobs):
   out.append(a);write(D/'p3pick.json',out)
