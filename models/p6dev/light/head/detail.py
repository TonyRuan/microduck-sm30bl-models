from build import *
for s in 'LR':
 a,X=layout(s);A=solid(a);Y=np.linalg.inv(X)
 for key,c in windows(s).items():
  print(s,key,end=': ')
  for d in [0.,1.,2.,3.,4.,5.]:
   c=windows(s,-d)[key].transform(Y[:3])
   B=A-c
   m=mesh(B)
   b=tr.load_mesh(BytesIO(m.export(file_type='stl')),file_type='stl')
   print((m.euler_number-a.euler_number,b.euler_number-a.euler_number,len(B.decompose())),end=' ')
  print()
