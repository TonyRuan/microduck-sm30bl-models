from base import *
g,ob=load()
for n in ['body_L','body_R','rear_tray','trunk','cargo_and_nuts','tray_bolts']:
 t=ob[n][1]
 print(n,'vol',t.volume,t.bounds)
 if n in ['body_L','body_R','trunk']:
  t=tm.boolean.intersection([t,tm.creation.box(extents=[85,60,190],transform=tm.transformations.translation_matrix([-84,0,175]))],engine='manifold')
 parts=t.split(only_watertight=False)
 for piece in sorted(parts,key=lambda x:-abs(x.volume))[:6]:
  print(' ',piece.volume,piece.bounds.round(2),piece.center_mass.round(2))
 t.export('_'+n+'.stl')
