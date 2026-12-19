from design import *
from scipy.linalg import eigvalsh
def results(k,m,h):
 p=prepare(m,h,k);v=np.ones(len(p['ids']))
 # complementary work: recover the full compliance influence matrix including cross terms
 n=len(p['cases']);oldf=p['f']
 fe=FE(p);data=np.bincount(fe.inv,fe.v*v[fe.ele])
 rhs=np.array(oldf[p['free']],order='F',copy=True)
 code=fe.solve(*rhs.shape,*(a.ctypes.data for a in [fe.cols,fe.rows,data,rhs]))
 assert code==0
 C=oldf[p['free']].T@rhs
 assert np.allclose(C,C.T,atol=1e-8)
 f=oldf.reshape(-1,3,n)
 sel=np.flatnonzero(np.max(abs(f),axis=(1,2))>0)
 fix=np.setdiff1d(np.arange(p['nodes'].size),p['free'])
 bc=np.r_[p['nodes'][sel].ravel(),f[sel].ravel(),p['nodes'][fix//3].ravel(),fix%3]
 return C,hashlib.sha256(bc.tobytes()).hexdigest(),p['omitted']
def test(k,tags,h):
 a,b,o=results(k,old(k),h)
 out={}
 for tag in tags:
  d=D/'trials'/tag
  try:
   c,g,oc=results(k,tm.load(d/(keys[k]+'.stl')),h)
   r=np.diag(a)/np.diag(c)
   e=eigvalsh(a,c);print(k,h,tag, 'min',round(min(r),4),'mixed',round(e[0],4),'matched',b==g,'omitted',oc,flush=True)
   out[tag]=dict(old=a.tolist(),new=c.tolist(),ratios=r.tolist(),mixed=e.tolist(),baseline_nodes_hash=b,candidate_nodes_hash=g,old_discard=o,omitted=oc)
  except Exception as ex:print('FAIL',ex)
 (D/f'test{k}_{h}.json').write_text(json.dumps(out,indent=1))
if __name__=='__main__':
 for k in map(int,sys.argv[1:]):
  tags=[[],['12','34','64','83','high22'],['12','34','high12','high22','high34','high48'],['34','64'],['34']][k]
  test(k,tags,[0,.78,.74,.52,.36][k])
