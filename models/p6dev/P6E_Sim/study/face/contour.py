from simp import *
import contourpy
from PIL import Image,ImageDraw
def contours(folder,level,rad=2.35,frame=-1):
 with np.load(folder/'density.npz')as a:
  X=a['xy'];f=a['frames'][frame];f[a['inside'].reshape(f.shape)==False]=1.
 cg=contourpy.contour_generator(X[:,:,0],X[:,:,1],f,fill_type='OuterOffset')
 pts,offsets=cg.filled(-.2,level)
 raw=s.union_all([Polygon(p[:idx[1]],[p[x:y] for x,y in zip(idx[1:],idx[2:])]) for p,idx in zip(pts,offsets)]).buffer(0)
 raw=raw.simplify(.31).buffer(1.1).buffer(-1.1).intersection(domain)
 # Blend only the solved zero-density set, keep stock protected zones unchanged.
 opened=raw.buffer(-rad).buffer(rad-.03).simplify(.035)
 cuts=[p for p in s.get_parts(opened) if p.area>36 and not p.interiors]
 if min([p.distance(q)for i,p in enumerate(cuts)for q in cuts[i+1:]]+[10])<2.6:
  cuts=[q for p in cuts for q in s.get_parts(p.buffer(-.55)) if q.area>35]
 return cuts
def pic(cuts,path):
 im=Image.new('RGB',(1130,560),'white');dr=ImageDraw.Draw(im)
 for i,q in enumerate(paths+list(cuts)):
  dr.polygon([(int(x*8+5),int(555-y*8)) for x,y in q.exterior.coords],fill=['#22404a','white'][i>0])
 for c in [Point(*eye).buffer(18.45),Point(31.59,42.93).buffer(7.8)]:
  dr.line([(int(x*8+5),int(555-y*8)) for x,y in c.exterior.coords],fill='#ffd975',width=4)
 im.save(path)
def score(cuts,h=.68,validation=False):
 fea,pos,*_=build(h,profile.difference(s.union_all(cuts)),validation=validation)
 return fea(np.ones(len(pos)))[0]
def publish(cuts,path):
 cutters=[tm.creation.extrude_polygon(x,6,engine='manifold').apply_translation([0,0,-1])for x in cuts]
 m=tm.boolean.difference([stock,*cutters],engine='manifold')
 m.export(path);m=tm.load(path)
 assert m.body_count==1 and m.is_volume and m.is_watertight and np.max(abs(m.bounds-stock.bounds))<.001
 assert stock.euler_number-m.euler_number==2*len(cuts)
 return m
def gap(cuts):return min([p.distance(q)for i,p in enumerate(cuts)for q in cuts[i+1:]]+[100])
def sweep(folder):
 base=score([]);after=sections(tm.load(P/'P6D_FDM/print/face.stl'))[1:];print('P6D', (base/score(after)).round(3))
 for x in np.arange(.3,.75,.1):
  cuts=contours(folder,x);ratio=base/score(cuts)
  print(round(x,1),len(cuts),round(sum(p.area for p in cuts)),round(gap(cuts),2),ratio.round(3),flush=True)
  pic(cuts,folder/('pic%.1f.png'%x))
if __name__=='__main__':sweep(D/sys.argv[1])
