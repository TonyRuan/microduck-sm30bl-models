from run import *
import tempfile
def test(inp):
 suite,k=inp
 key,mode=suite.split('_')
 a=next(a for a in cases(key) if a['tag']==k)
 p=H/'out'/suite
 with tempfile.TemporaryDirectory()as t:
  o=Path(t)
  j=one((a,mode,key,o))
  with np.load(o/(k+'.npz'))as u,np.load(p/(k+'.npz'))as v:
   return [suite,k,*[float(abs(v[f]-u[f]).max()) for f in ('ctrl','qpos')]]
if __name__=='__main__':
 issues=[(u,v)for u,v,status,t in read(H/'data/replay.json')if status!='same' and 'dropout' not in u]
 with Pool(2)as p:rows=p.map(test,issues)
 print(rows);save(H/'data/rechecked.json',rows)
