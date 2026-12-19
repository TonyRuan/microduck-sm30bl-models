from check import *
if __name__=='__main__':
 g=Guard();dst=D/sys.argv[1];ms=setup(dst);cases={}
 for k in ['ff','fb','prone','back']:
  f=D.parent/'recovery/results'/(k+'.npz')
  if not f.exists():continue
  print(k,flush=True);q=np.load(f)['qpos']
  cases[k]=dynamic(g,q,ms);cases[k]['source_sha256']=sha(f)
  save(dst/'trial.json',cases)
