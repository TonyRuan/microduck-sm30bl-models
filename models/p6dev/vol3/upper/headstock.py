from pathlib import Path
import sys
U=Path(__file__).resolve().parent; SA=U.parents[1]/'shell_audit'
sys.path.insert(0,str(SA))
from build_stock import *
from build import box,core
import solve
def save(p,q):p.write_text(json.dumps(q,indent=1,ensure_ascii=False,default=lambda v:v.tolist()))
def new(s):
 S=1 if s=='L'else -1
 k='head_'+s
 pre=original(k);a=solid(pre);cs=cut(k)
 if s=='L':cs[0]=cs[0]-(box([-36,3,373],[-4,28,430])-core(pre,1.25))
 # Undo the two legacy recessed upper-beak pockets as well as the five long slots.
 q=max((a-cs[0]).decompose(),key=lambda z:z.volume())+toe(S)
 slots,stat=upper(q,s)
 stock=q+slots+solid(tr.load(SA/f'lower/added_{s}.stl'))
 previous=solid(tr.load(SA/('fixed_L.stl'if s=='L' else 'stock_R.stl')))
 print('recesses',stock.volume()-previous.volume())
 # Inward rib volume on two open lobes. Stay inside the wall of the thinning tool so
 # none of the extra design space extends through an original surface or the seam.
 mask=(box([69,6,383],[115,72,428])+box([-15,31,378],[17,60,425])).scale([1,S,1])
 envelope=core(pre,4.8)
 inner=core(original("head_R"),.91).scale((1,-S,1)).translate((0,-.32 if S==1 else 0,0))
 extra=((inner^mask)-envelope)
 if s=='L':extra=extra-box([13.2,47,363],[24,69,383]) # SM30BL lever flange above mouth
 # Clip to the neighborhood of the interior skin. A remnant of the shell's inner liner
 # at x=110 must not become a freely floating second layer.
 wt=stock+extra
 comp=sorted(wt.decompose(),key=lambda t:-t.volume());wt=comp[0].simplify(.0005)
 print(k,stock.volume(),wt.volume(),wt.genus(),'genus old',stock.genus(),'excess subtract',(previous-wt).volume(),[v.volume() for v in comp[1:]][:8])
 assert (previous-wt).volume()<.12
 for i,b in enumerate([stock,wt]):
  m=mesh(b);print(i,m.bounds,m.body_count,m.is_watertight)
  np.savez_compressed(U/('stock'+str(i)+s+'.npz'),v=m.vertices,f=m.faces)
 save(U/f'growth{s}.json',dict(prior=previous.volume(),stock=stock.volume(),envelope=wt.volume(),removed=(previous-wt).volume(),stock_genus=stock.genus(),genus=wt.genus()))
def blank(s,i=1):
 q=np.load(U/f'stock{i}{s}.npz');return tr.Trimesh(q['v'],q['f'])
def lock(s,v):
 x,y,z=v.T;y=abs(y)
 orig=solve.protect(s,v)
 # Preserve the repaired crown and the full 9mm support zones. Release both shallow pockets.
 plate=(x>=82.9)&(x<123.5)&(y>4.75)&(y<48.5)&(z>345.1)&(z<349.6)
 if s=='L':orig|=(x< -4)&(x>-36)&(y<29)&(z>374)
 return orig & ~plate
if __name__=='__main__':
 for s in 'LR':new(s)
