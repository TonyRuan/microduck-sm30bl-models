from sprint import *
def make(k,v):
 z=read(B/'timed10.json')
 z.update(source='balance15',search='multi-condition feedback refinement with unchanged standing pose',period_s=v[0],pitch_trim=12.7,parameters=list(map(float,v)))
 save(k,z)
def pick(f,i):
 return np.array(next(x for x in read(f) if x['id']==i)['ctrl'])
if __name__=='__main__':
 v=base.copy();v[5]=.022;v[28]=-.296;make('stable.json',v)
 import shutil
 for file in ['bounds.json','foot.py','feedback.py']:
  shutil.copy2(B/file,D/file)
 t=(B/'verify.py').read_text().split('def worker(')[0]
 t=t.replace("D/(case+'.xml')","os.getenv('MODEL',str(D.parent.parent/'balance15/study/simulation/balance.xml'))").replace('import sys','import sys').replace('from foot import','import os\nfrom foot import').replace("O=D.parent/'metrics'","O=D/os.environ.get('OUT','check');O.mkdir(exist_ok=True)").replace(" for j in range(1000):"," rng=np.random.default_rng(8765+abs(lag))\n for j in range(1000):\n  delay=lag if lag>=0 else int(rng.integers(0,1-lag))").replace("if i==lag:","if i==delay:").replace("file=case+'_'+profile","file=case+'_'+profile+'_'+str(ratio)+'_'+str(lag)")
 t+="""
def run_one(job):
 return run(job, bool(not os.getenv('NOTRACE') and job[2:]==(1.,0,.75,0,0)))
if __name__=='__main__':
 cases=[(1.,0),(1.,5),(1.,10),(.85,0),(.9,5),(.75,0),(1.,-5),(1.,-10),(.9,-5)]
 variations=[(ratio,lag,.75,0,0)for ratio,lag in cases]+[(1.,0,mu,0,0)for mu in [.5,1.]]+[(1.,0,.75,w,0)for w in [-30,30]]+[(1.,0,.75,0,v)for v in [-.03,.03]]
 profiles=sys.argv[1:] or ['stable']
 jobs=[('balance',p,*q) for p in profiles for q in variations]
 with mp.Pool(6)as pool:data=pool.map(run_one,jobs,chunksize=1)
 save(O/'summary.json',data)
"""
 (D/'probe.py').write_text(t)
