from cut import *
from fea import grid
tmp=Path('.')
for s in 'LR':
 print(s)
 obj=Shell(s,59);a=np.load(tmp/f'{s}.npz');v=a['xyz']
 m=tr.load(D/f'firm/head_{s}.stl');M=m.apply_transform(obj.X)
 base=tr.load(P/f'P6C/P6/simulation/assets/head_{s}.stl')
 dx=1.;edges=[np.arange(l-1.324*dx,h+2*dx,dx)for l,h in base.bounds.T];org=np.array([e[0]for e in edges])
 before=grid(base,edges);after=grid(M,edges)
 ijk=np.rint(v-org-.5).astype(int);cut=before[tuple(ijk.T)]&~after[tuple(ijk.T)]
 print('grid',before.sum(),after.sum(),(before&~after).sum(),(after&~before).sum(),'cut',cut.sum(),'disagreement',np.logical_xor(cut,a['cut']).sum())
 for k in a.files[1:]:
  if k=='rho': continue
  bb= cut&a[k];print(k,bb.sum(),end='  ')
 print()
 near=cKDTree(obj.contact).query(v)[0]
 y=np.abs(v[:,1]);x=v[:,0];z=v[:,2]
 q=json.loads((D/'mounts.json').read_text())[s];u=(v-q['center'])@q['u'];w=(v-q['center'])@q['v'];n=(v-q['center'])@q['normal']
 patch=np.zeros(len(v),bool)
 sign=1 if s=='L' else -1
 for p in [[149,64*sign,334],[148,7*sign,421],[148,35*sign,416],[140,70*sign,369],([-28,46*sign,358] if s=='L' else [-26,-49,349]),([-15,17,402] if s=='L' else [-29,-4,397])]:
  patch|=np.linalg.norm(v-p,axis=1)<=8
 for radius in [9,8,7,6]:
  lock=(near<radius)|patch|a['hinge-13.5']|a['hinge4.5']|a['lip']|a['skirt']|((abs(u)<12.2)&(abs(w)<12.2)&(n>-2.2)&(n<26))|a['bill']|a['seam']
  for z0 in (369.64,392.84):
   lock|=(x>120)&(x<133)&(abs(y-49.6)<7.7)&(abs(z-z0)<7.7)
  print(radius,'new fixed',lock.sum(),'new free',(~lock).sum(),(~lock).mean(),'additional',((~lock)&a['fixed']).sum(),'newly locked',((lock)&~a['fixed']).sum(),'cut&locked',np.sum(lock&cut))
 print('rejected: ')
 won=obj.generate(.73)
 for tag,rot,d0,d1,w in obj.regions(.73):
  c=prism(w,rot,d0,d1);removed=obj.A^c;vol=removed.volume();k=mesh(removed)
  if min(abs(vol-z[-1]['vol'])for z in won)<.1:continue
  print(tag,round(vol), w.bounds, 'nearest chosen',sorted([(round(removed.min_gap(z[2],6),2),z[-1]['view'])for z in won])[:2])
