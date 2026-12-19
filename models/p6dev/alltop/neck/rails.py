"""Widen original edge ribs inward within the unmodified channel envelope. No change outside Z=242.2–276.8."""
from extract import *
def ribs(k,width):
 sgn=(1 if k=='neck_front'else-1)
 lo=75.63942 if sgn==1 else 28.53942
 hi=69.28954 if sgn==1 else 22.18954
 cuts=[]
 for side in [-1,1]:
  t=md.Manifold.cube([1.26,width+.2,34.6]).translate([-.26,-.2,242.2])
  t=t.transform([[sgn,0,(hi-lo)/35,lo-(hi-lo)*242/35],[0,-side,0,-3+side*4.75],[0,0,1,0]])
  cuts.append(t)
 return cuts[0]+cuts[1]
def run(k,ts):
 m=loadpart(k);s=solid(m)
 for t,width in ts:
  u,e,lost=export(k,(s+ribs(k,width))-necktool(k,t),path(k,f'w{round(t*100):02d}'))
  print(k,t,width,'volume',round(u.volume),'fraction',round(u.volume/m.volume,4),'eps',e,'islands',len(lost),flush=True)
if __name__=='__main__':
 for k in parts[-2:]:run(k,[(.035,.55),(.05,.72),(.07,.82),(.10,1.),(.14,1.15),(.18,1.6)])
