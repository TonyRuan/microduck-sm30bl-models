from pathlib import Path
import sys,json,numpy as np,multiprocessing as mp
D=Path(__file__).resolve().parent;M=D/'MicroDuck_SM30BL_P1/checks';T=M.parent/'simulation'
def init():
 global g,scan
 sys.path.insert(0,str(D.parent/'form15'))
 import check15
 g=check15.cad('plain');scan=check15.check
 from validate import add
 import trimesh as tm
 for k in ['trunk','skin/left_foot','skin/right_foot','left_shin','right_shin','left_roll_pitch','right_roll_pitch','head_yaw_roll']:
  f=D/'cad'/(k.split('/')[-1]+'.stl')
  if f.is_file():add(g,k,g.node[g.names.index(k)],tm.load(f))
 assert list(g.joint_names)==list(json.loads((T/'bounds.json').read_text()))
def job(z):
 name,poses=z
 a=scan(poses,g)
 print(name,a['count'],a['clashes'],list(a['hits'])[:5],flush=True)
 return name,a
if __name__=='__main__':
 a=np.load(M/'balance_tuned.npz')
 b=json.loads((M/'loadcases.json').read_text())
 sequence=np.deg2rad(np.linspace(b['balance']['angles'],b['ready']['angles'],201))
 rng=np.random.default_rng(33309)
 low,high=np.deg2rad(list(json.loads((T/'bounds.json').read_text()).values())).T
 jobs=[('balance_walk',a['qpos'][:,7:]),('transition',sequence),('sample',rng.uniform(low,high,(1200,15))),('corners',np.where(rng.integers(0,2,(800,15)),low,high))]
 for k in ['balance','ready']:
  q=np.load(M/(k+'_poses_deg.npz'))
  jobs.extend([(k+'_'+key,np.deg2rad(q[key][:181]))for key in ['nod2.5','dip_15','dip_20']])
 if (M/'balance_timed5.npz').exists():jobs.append(('timed5',np.load(M/'balance_timed5.npz')['qpos'][:,7:]))
 with mp.Pool(5,initializer=init)as pool:out=dict(pool.imap(job,jobs))
 (M/'surface_checks.json').write_text(json.dumps(out,indent=2)+'\n')
