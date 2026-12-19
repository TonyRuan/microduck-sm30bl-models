from geom import *
import shapely as sh
def at(k):
 return solid(tr.load(basefiles['left_'+k]))
def atY(o,y):
 return o.transform(np.eye(3,4)[[2,0,1]]).slice(y)
def profile(q,l):
 for y in [86,88.7,90.,92.,94.,95.1,96.5,99.,103.,105.]:
  print('Y',y)
  for a in atY(q,y).simplify(.2).to_polygons():
   p=sh.Polygon(a[:,::-1]).intersection(sh.box(*l))
   if p.is_empty:continue
   for m in sh.get_parts(p):
    if m.geom_type=='Polygon':print(np.array(m.exterior.coords)[:-1].round(1).tolist())
T=at('thigh');S=at('shin')
profile(S,[-43,67,-16,90]);print('thigh');profile(T,[-35,101,-10,127])
