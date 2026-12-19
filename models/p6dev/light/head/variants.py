from build import *
for s in 'LR':
 a,X=layout(s);A=solid(a.copy().apply_transform(X))
 npz=np.load(H/f'head_{s}.npz')
 vv=npz['v'][npz['gap'].min(0)<=.5]
 print(s)
 for points,plane in [([(29,355),(36,355),(35,378),(28.6,378)],'back'),([(29.8,355),(36,355),(35,373),(29.8,373)],'back'),([(30,355),(36,355),(35,363),(30,363)],'back'),([(31,355),(36,355),(36,371),(31,371)],'back'),([(-4,29),(-3,49),(12,50)],'roof')]:
  pts=np.asarray(points,dtype=float);r=2.
  bar=md.CrossSection(pts[ConvexHull(pts).vertices]).offset(-r,md.JoinType.Miter)
  ok=True
  for d in [0,3]:
   cut=bar.offset(r+d,md.JoinType.Round,quality=48).extrude(38).translate([0,0,-55 if plane=='back' else 295])
   if plane=='back':cut=cut.transform(np.array([[0.,0.,1.,0.],[1.,0.,0.,0.],[0.,1.,0.,0.]]))
   if s=='R':cut=cut.scale((1.,-1.,1.))
   B=A-cut
   ok=ok and len(B.decompose())==1 and B.genus()==A.genus()+1
   if d==0:
    v=A^cut
    print(points,len(v.decompose()),round(v.volume(),0),round(cKDTree(vv).query(mesh(v).vertices)[0].min(),2),end=' ')
  print(ok)
