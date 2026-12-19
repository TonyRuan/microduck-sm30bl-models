from pathlib import Path
p=Path('headstock.py')
p.write_text(p.read_text().replace('extra=((inner^mask)-envelope)','''extra=((inner^mask)-envelope)
 if s=='L':extra=extra-box([13.2,47,363],[24,69,383]) # SM30BL lever flange above mouth'''))
p=Path('contours.py')
p.write_text(p.read_text().replace('def clear_short', '''def isosurface(y,origin,dx,eps=.1):
 for lev in (0.,.000023,-.000017,.00017,-.0002,.00035):
  try:
   v,f,*_=marching_cubes(y,lev,allow_degenerate=False)
   m=tm.Trimesh(v.astype(float)*dx+origin,f,process=False)
   if m.volume<0:m.invert()
   s=solid(m).simplify(eps)
   if s.status()==md.Error.NoError:return s
  except Exception:continue
 raise ValueError('iso')
def clear_short''').replace('th=tag*.01;val=np.minimum.reduce([th-w,','''th=(tag%100)*.01
  z=w
  if k.startswith('neck') and tag>=100:
   outside=np.zeros(shape,bool);outside[tuple(ii.T)]=True
   depth=edt(outside)
   z=w - (.12 if tag<200 else .21)*np.clip(1.8-depth,0,1.36)
  val=np.minimum.reduce([th-z,'''))
