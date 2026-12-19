from extract import *
from keel import keel
o=solid(orig('trunk'));T=align('trunk')
for d in [.22,.40]:
 q=keel(o,d);print(d,q.status(),q.genus(),q.volume(),flush=True)
 for tol in (0,.003,.012,.031):
  s=q.simplify(tol);m=mesh(s)
  print(tol,[(b.is_volume,b.body_count,np.sum(np.bincount(b.edges_unique_inverse)>2))for b in [asstl(m),asstl(m.copy().apply_transform(T))]],flush=True)
 np.savez_compressed(f'trunk_print_{d}.npz',vertices=mesh(q).vertices,faces=mesh(q).faces)
