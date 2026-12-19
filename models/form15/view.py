import csv,sys
from pathlib import Path
def rows(fn):return [{k:float(z)for k,z in t.items()}for t in csv.DictReader(open(Path(__file__).parent/'data'/fn))]
def ok(a):return not a['err_ms'] and a['s']>5 and a['dx']>=.304 and abs(a['dy'])<.055
def score(a):return a['sat_pct']*.016+a['leg_max_rms']+.32*a['neck_rms']+.2*a['stand_leg']+.21*a['leg_sum2']+.4*abs(a['dy'])
def top(rs,n):
 print('all',len(rs),'pass',sum(map(ok,rs)));print(*rs[0])
 for a in sorted(filter(ok,rs),key=score)[:n]:print(*[round(z,3) for z in a.values()])
if __name__=='__main__':
 rs=rows(sys.argv[1])
 top(rs,12)
 for w in sorted({a['d']for a in rs}):top([a for a in rs if a['d']==w],1)
