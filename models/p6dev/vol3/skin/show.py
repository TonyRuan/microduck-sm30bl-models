from model import *
from PIL import Image,ImageDraw,ImageFont
from itertools import product
def path(o):
 r=sh.Polygon()
 for q in o.project().to_polygons():
    if len(q)>=3:r=r.symmetric_difference(sh.Polygon(q).buffer(0))
 return r
def spans(o):
    if not o.is_empty:
        if o.geom_type=='Polygon':yield o
        elif o.geom_type=='MultiPolygon':
            for v in o.geoms:yield v
def draw(im,shape,x,y,w,h,fill='#075961',fixed=None):
    dr=ImageDraw.Draw(im);u,v,U,V=fixed or shape.bounds
    scale=min(w/(U-u),h/(V-v))
    for a in sorted(spans(shape),key=lambda p:-p.area):
        for i,b in enumerate([a.exterior,*a.interiors]):
            if len(b.coords)>2:dr.polygon([(x+(z-u)*scale,y+(V-t)*scale)for z,t in b.coords],fill='white'if i else fill)
def panel():
 im=Image.new('RGB',(1250,1190),'#f4f6f3');dr=ImageDraw.Draw(im)
 font=ImageFont.truetype('/System/Library/Fonts/STHeiti Medium.ttc',21)
 for j,k in enumerate(N):
    s=solid(tm.load(D/'print'/(k+'.stl')).apply_transform(np.linalg.inv(layout(k)[0])))
    if j<2:
        for a,lo in enumerate([25.,42.5,220.]):
            mat=np.eye(3,4)[[[1,2,0],[0,2,1],[0,1,2]][a]]
            q=path(s.trim_by_plane(np.eye(3)[a],lo).transform(mat))
            draw(im,q,10+390*a,44+300*j,373,250)
    elif j==2:
        draw(im,path(s),20,650,595,420)
    else:
        m=s.trim_by_plane([0,0,-1],-334.)
        draw(im,path(m),690,650,520,510)
    dr.text((20 if j<3 else 690,10+300*min(j,2)),k,fill='#082a2c',font=font)
 im.save(D/'review.png')
if __name__=='__main__':panel()
