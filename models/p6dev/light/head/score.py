from build import *
for s in 'LR':
 a,X=layout(s);A=solid(a.copy().apply_transform(X))
 c=windows(s)
 actual={k:A^v for k,v in c.items()}
 npz=np.load(H/f'head_{s}.npz')
 vv=npz['v'][npz['gap'].min(0)<=.5]
 for i,(k,v) in enumerate(actual.items()):
  print(s,k,len(v.decompose()),[(k1,round(g,2))for k1,v1 in list(actual.items())[i+1:] if (g:=v.min_gap(v1,6))<6], 'contact sample',round(cKDTree(vv).query(mesh(v).vertices)[0].min(),2))
  if k=='fore_cheek':print(v.bounding_box())
 for d in [2.6,3]:
  for k,v in windows(s,-d).items():
   B=A-v
   if B.genus()!=A.genus()+1 or len(B.decompose())>1:print('WARN',s,k,d)
