"""One-factor comparison. Same 1mm grid, 6 clamped load cases, OC and filter as P6F.
A = prior geometry, B = authorized grille + earlier slots restored, C = local rear repair.
Control total integral of density, not the fraction over a changing set of voxels.
"""
from inspectmesh import *
from scipy.spatial import cKDTree
import simp,fea
def get(s,label):
 if label=='A':return src(s)
 if label=='B':return tr.load(D/f'stock_{s}.stl')
 if label=='U':return tr.load(D/f'undo_{s}.stl')
 return tr.load(D/f'fixed_{s}.stl')
def protect(s,v):
 x,y,z=v.T;y=abs(y);sign=1 if s=='L'else -1
 g=np.load(P/f'head_review/head_{s}.npz')
 near=cKDTree(g['v'][g['gap'].min(0)<=.5]).query(v)[0]
 q=json.loads((H/'mounts.json').read_text())[s];u=(v-q['center'])@q['u'];w=(v-q['center'])@q['v'];n=(v-q['center'])@q['normal']
 saved=(near<9.)|(y<4.)|((abs(u)<12.4)&(abs(w)<12.4)&(n>-2.5)&(n<32))
 for pos in [[149,64*sign,334],[148,7*sign,421],[148,35*sign,416],[140,70*sign,369],([-28,46*sign,358] if s=='L' else [-26,-49,349]),([-15,17,402] if s=='L' else [-29,-4,397])]:
  saved|=np.linalg.norm(v-pos,axis=1)<8.2
 for h in [369.64,392.84]:
  saved|=(x>116)&(x<135)&(abs(y-49.6)<9)&(abs(z-h)<7.5)
 for a in (-13.5,4.5):saved|=(np.hypot(x-a,z-346)<6.5)
 # retain the contact toe, rim, mounting ledges and hinge line. Free non-contact upper beak plate.
 plate=(x>=83)&(x<=101)&(y<49.1)&(z>=345)&(z<349)
 saved|=(x>135)|((x>70)&(z<352)&~plate)|((z>345)&(z<352)&(x<45))|((x<0)&(y<31)&(z<340)&(x>-15))
 return saved
def start(s,label,budget):
 out=D/label;out.mkdir(exist_ok=True)
 m=get(s,label)
 base=src(s)
 assert np.allclose(m.bounds,base.bounds,atol=1e-5,rtol=0)
 # Use the same node ID by coordinate for all loaded and constrained points.
 from fea import prepare
 def force(mesh,dx,side):
  pts,ids,ke,f,free,xyz,spec=prepare(mesh,dx,side)
  if label=='A':return pts,ids,ke,f,free,xyz,spec
  _,_,_,f0,fr0,xyz0,spec0=prepare(base,dx,side)
  fixed=np.ones(len(f0),bool);fixed[fr0]=False
  ix=np.flatnonzero(np.any(f0,axis=1)|fixed)
  err,i=cKDTree(xyz).query(xyz0[ix//3]);assert err.max()<1e-6
  dst=3*i+ix%3
  load=np.zeros_like(f);load[dst]=f0[ix]
  fr=np.ones(len(f),bool);fr[dst[fixed[ix]]]=False
  spec['clamp_nodes']=spec0['clamp_nodes'];spec['load_nodes']=spec0['load_nodes']
  return pts,ids,ke,load,np.flatnonzero(fr),xyz,spec
 old=np.load(H/f'v59/field{s}.npz')
 target=len(old['fixed'])-np.sum(~old['fixed'])*(1-budget)
 # Keep identical factorization, derivative check, OC and iteration count.
 class S(simp.System):pass
 import inspect,textwrap
 src0=textwrap.dedent(inspect.getsource(simp.System.__init__))
 src0=src0.replace("base=tm.load(P/f'P6C/P6/simulation/assets/head_{side}.stl')","base=stock").split("np.testing.assert_allclose")[0]
 ns=dict(vars(simp),prepare=force,stock=m)
 exec(src0,ns)
 S.__init__=ns['__init__']
 system=S(s)
 orig=system.ref.copy()
 system.ref=np.array(json.loads((H/f'v59/trace{s}.json').read_text())['ref'])
 if label=='A':np.testing.assert_allclose(orig,system.ref,rtol=1e-5)
 simp.System=lambda side: system
 simp.domain=protect;simp.out=out
 fix=protect(s,system.pts)
 frac=(target-fix.sum())/(~fix).sum()
 print('STOCK',s,label,frac,fix.mean(),target,orig,flush=True)
 obj=simp.Opt(s,frac)
 obj.solve()
 r=dict(volume_target=target,free=int((~fix).sum()),fixed=int(fix.sum()),fraction=frac,solid_C=orig.tolist())
 (out/f'budget{s}.json').write_text(json.dumps(r,indent=2))
if __name__=='__main__':start(sys.argv[1],sys.argv[2],.59)
