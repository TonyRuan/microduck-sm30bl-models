from surface import *
k='trunk';b=raw(k);T=align(k);c=largest(b-cutter(k,.20))
print('b,c',b.volume(),c.volume(),len(c.decompose()),b.genus(),c.genus(),c.status(),len(c.decompose()))
for tol in (None,.0001,.005,.018):
 o=c if tol is None else c.simplify(tol)
 m=clean(mesh(o),T);u=asstl(m);pr=m.copy().apply_transform(T);w=asstl(pr)
 print(tol,'volume',u.volume)
 for m in [m,u,w]:
  print(len(m.faces),m.is_volume,m.body_count,m.is_watertight,m.is_winding_consistent,m.euler_number)
  bad=np.where(np.bincount(m.edges_unique_inverse)!=2)[0]
  print(len(bad),np.round(m.vertices[m.edges_unique[bad]].mean(axis=1)[:8],4))
