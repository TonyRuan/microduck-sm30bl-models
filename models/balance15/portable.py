from build import *
p=(S/'duck_env.py').read_text()
p=p.replace('from reference','from feedback').replace("variant='simple'","variant='balance'").replace("('simple','reference')","('simple','balance')").replace("limits.json","bounds.json").replace("TrimPolicy(m,D/'full_control.json')","TrimPolicy(m,D/('tuned.json' if self.variant=='balance' else 'full_control.json'))\n        r.pitch_trim=12.7 if self.variant=='balance' else 14.")
p=p.replace("if period_s not in (.320,.336): raise ValueError('Available test periods: 0.320 or 0.336 s')","if period_s!=.320: raise ValueError('Reference period is 320 ms')")
p=p.replace("for name in ['simple']:","for name in ['simple','balance']:").replace("expected=np.load(D/(name+'.npz'))","expected=np.load(D.parent/'metrics'/('balance_tuned.npz' if name=='balance' else 'simple_full_control.npz'))")
p=p.replace("env.reset();worst=0","env.reset();worst=0;path=expected['qpos']").replace("expected['qpos'][i+1]","path[i+1]")
(O/'duck_env.py').write_text(p)
p=O/'verify.py'
txt=p.read_text().split("if __name__=='__main__':")[0]
txt+="""
if __name__=='__main__':
 jobs=alljobs()
 with mp.Pool(7)as pool:
  data=pool.map(worker,jobs,chunksize=1)
  save(O/'trials.json',data)
  pool.starmap(run,[((k,'full_control',1,0,.75,0,0),True)for k in ('bias','pose')])
  later=[('balance',a,r,t,.75,0,0) for a in ['timed5','timed10']for r,t in [(1,0),(1,5),(1,10),(.9,5),(.85,0)]]
  timed=pool.starmap(run,[(j, j[2]==1 and j[3]==int(j[1][5:])) for j in later])
  save(O/'timed_tests.json',timed)
"""
p.write_text(txt)
