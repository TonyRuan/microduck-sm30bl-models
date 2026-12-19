from search import *
from functional import *
import search
def candidate(side='left',u=58,left=-61,fw=53,fwx=-19,back=89,bottom=79.15,cap=86.60,extend=0,cut=0,cheek=0,fu=0):
 pri,cuts,lands=base(side);m=pri
 if u:
  w=md.Manifold.batch_hull([bb(-66,-33,78,95,bottom,cap),bb(left,-24,u,84,bottom,cap)])
  w-=bb(-73,-45,51,62.85,85.85,108)
  m+=w
 if fw:
  z=md.Manifold.batch_hull([bb(-28.78,fwx,fw,80.,42.5,65),bb(-28.78,-19.,fw+fu,79.,60.,cap)])
  z-=md.Manifold.batch_hull([bb(-24.31,10,35,105,-10,44.75),bb(-13.96,10,35,105,-10,60.05)])
  m+=z
 if back:
  t=md.Manifold.batch_hull([bb(-33.95,-22,81.8,back,49.,66.),bb(-31.,-20,81.8,back+3,56.,67.)])
  m+=t
 if extend:
  m+=bb(-28.72,-21.,fw-3.,63,53.,74.)
 if cheek:
  m+=bb(-54,-36,93.1,106.,cheek,85.8)
 if cut:
  m-=md.Manifold.batch_hull([bb(-14.-cut,-11.,52,80.,66,88),bb(-17.,-10.,57,80.,54,85)])
 m=(m-cuts).simplify(.002);m=max(m.decompose(),key=lambda m:m.volume())
 return m if side=='left' else m.mirror([0,1,0])
search.make=candidate
opts={21:dict(),22:dict(u=62,fw=53,fwx=-18,back=90),23:dict(u=61,fw=51,back=90,cheek=68),24:dict(u=64,fw=49,back=91,fu=6),25:dict(u=57,fw=51,fwx=-19,back=0),26:dict(u=61,fw=51,back=88,cut=4),27:dict(u=60,fw=54,fwx=-17,back=91,cheek=69),28:dict(u=63,fw=53,fwx=-19,back=88),29:dict(u=57,fw=50,back=90,cheek=66),30:dict(u=67,fw=52,fwx=-16,back=90)}
if __name__=='__main__':batch(opts)
