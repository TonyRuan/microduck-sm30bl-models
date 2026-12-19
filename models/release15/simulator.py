from common import *
def prep():
 ctl=D/'control'
 copy(ctl/'heading17.json',S/'tuned.json')
 for file in ['foot.py','bounds.json']:copy(ctl/file,S/file)
 copy(B/'simulation/requirements.txt',S/'requirements.txt')
 (S/'feedback.py').write_text((ctl/'heading.py').read_text().replace('parameters.json','tuned.json').replace('self.pitch_trim=14','self.pitch_trim=12.7'))
 verify=(ctl/'probe_heading.py').read_text().replace('from heading','from feedback').replace("D/os.environ.get('OUT','check')","D.parent/'checks'").replace("os.getenv('MODEL',str(D.parent.parent/'balance15/study/simulation/balance.xml'))","D/(case+'.xml')").replace("file=case+'_'+profile+'_'+str(ratio)+'_'+str(lag)","file=case+'_'+profile").replace('run(job,save_trace=False)','run(job,save_trace=False,seconds=20)').replace('(4,20000,15)','(4,seconds*1000,15)').replace('range(1000)','range(seconds*50)')
 verify=verify.split('def run_one(job):')[0]+"""def run_one(args):
 job,seconds=args
 save_trace=(seconds==20 and job[2:]==(1.,0,.75,0,0))
 return run(job,save_trace,seconds)
if __name__=='__main__':
 cases=[(1.,0),(1.,5),(1.,10),(.85,0),(.9,5),(.75,0),(1.,-5),(1.,-10),(.9,-5)]
 variations=[(ratio,lag,.75,0,0)for ratio,lag in cases]+[(1.,0,mu,0,0)for mu in [.5,1.]]+[(1.,0,.75,w,0)for w in [-30,30]]+[(1.,0,.75,0,v)for v in [-.03,.03]]
 long=[(r,l,.75,0,0) for r,l in cases[:5]+[(1.,-10)]]
 with mp.Pool(5)as pool:
  for outputs,seconds,items in [('walk_tests',20,variations),('long',60,long)]:
   data=pool.map(run_one,[(('balance','tuned',*q),seconds)for q in items],chunksize=1)
   save(O/(outputs+'.json'),data)
"""
 (S/'verify.py').write_text(verify)
 (S/'loadtest.py').write_text((B/'simulation/loadtest.py').read_text().replace("('simple',3),('narrow',9.7),",""))
 env=(B/'simulation/duck_env.py').read_text().replace('.320','.340').replace('320 ms','340 ms').replace("variant in ('simple','balance')","variant == 'balance'").replace("('tuned.json' if self.variant=='balance' else 'full_control.json')","'tuned.json'").replace("12.7 if self.variant=='balance' else 14.","12.7").replace("['simple','balance']","['balance']").replace("'metrics'/('balance_tuned.npz' if name=='balance' else 'simple_full_control.npz')","'checks'/'balance_tuned.npz'")
 (S/'duck_env.py').write_text(env)
 guard=(B.parent/'guard.py').read_text().replace("M=D/'study/metrics';T=D/'study/simulation'","M=D/'MicroDuck_SM30BL_P1/checks';T=M.parent/'simulation'").replace(' assert list(g.joint_names)',""" from validate import add
 import trimesh as tm
 for k in ['trunk','skin/left_foot','skin/right_foot','left_shin','right_shin']:
  f=D/'cad'/(k.split('/')[-1]+'.stl')
  if f.is_file():add(g,k,g.node[g.names.index(k)],tm.load(f))
 assert list(g.joint_names)""")
 (D/'guard.py').write_text(guard)
if __name__=='__main__':prep()
