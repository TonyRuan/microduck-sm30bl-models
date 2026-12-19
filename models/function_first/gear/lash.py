"""First-flank contact on printed CAD. Small unloaded displacement. No elastic strain."""
from clear import *
def run():
 mesh={k:tm.load(D/'cad'/(k+'.stl')).apply_translation(-off) for k in ['A','BC','D']}
 req=fcl.CollisionRequest();g={k:fcl_obj(v) for k,v in mesh.items()}
 table={}
 for dc in [-.25,-.15,-.1,0,.1,.2]:
  errs=[];clash=[];turn=[]
  for a in np.linspace(-55,17,73):
   q=np.radians(a)
   mb=trans('BC',q);u,v=ang(phi+q);mb[:3,3]+=dc*np.array([u,0,v])
   mat(g['BC'],mb)
   def hit(k,dt):
    t=trans(k,q);t[:3,:3]=rot(dt)@t[:3,:3]
    mat(g[k],t)
    return bool(fcl.collide(g[k],g['BC'],req,fcl.CollisionResult()))
   if hit('A',0) or hit('D',0):clash.append(a);continue
   def first(k,sgn):
    l,h=0,.045
    assert hit(k,sgn*h),(a,k,sgn)
    for i in range(12):
     t=(h+l)/2
     if hit(k,sgn*t):h=t
     else:l=t
    return h
   gaps=[sum(first(k,s) for s in [-1,1]) for k in ['A','D']]
   turn.append(np.degrees(gaps[0]/ratio+gaps[1]))
  item=dict(initial_interference=len(clash),output_lash_range_deg=[min(turn),max(turn)] if turn else None)
  print(dc,item,flush=True);table[dc]=item
 (D/'lash.json').write_text(json.dumps(table,indent=2))
if __name__=='__main__':run()
