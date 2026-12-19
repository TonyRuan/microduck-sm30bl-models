"""Rebuild from pre-lightening source, retaining mounting, local thinning and beak contact."""
from restore import *
import hashlib
def toe(sign):
 def disk(x,z,r):return md.CrossSection.circle(r,96).translate([x,z])
 a=(disk(146.5,336.,6.)+disk(140.90,343.83,1.)+disk(142.,346.8,1.5)).hull()
 b=(disk(142.,346.8,1.5)+md.CrossSection.square([10.4,3.55]).translate([130.,344.75])+disk(140.90,343.83,1.)).hull()
 return (a+b).extrude(10).transform([[1,0,0,0],[0,0,1,59.12],[0,1,0,0]]).scale([1,sign,1])
def upper(o,s):
 sign=1 if s=='L' else -1
 out=[];stat=[]
 for i in range(7):
  yc=(-.16+sign*5.2*i)*sign
  y0=yc-1.40 if i else 0. if s=='L' else .36
  y1=yc+1.40
  # Follow both actual wall surfaces along each rim. Do not extend through the seam.
  vv=[];ff=[];ix=np.linspace(70.,98.55,20)
  for j,x in enumerate(ix):
   def rim(y):
    hit=o.ray_cast((x,y*sign,430),(x,y*sign,398))
    assert len(hit)==2,(i,x,y,len(hit))
    return np.array([h.position[2]for h in hit])
   h1=rim(y1);h0=rim(y0) if i else h1
   for y,h in [(y0,h0),(y1,h1)]:
    # Use a 0.035 mm inset on both sides, so the bridge meets the old edges without protruding.
    vv.extend([[x,y*sign,h[0]-.035],[x,y*sign,h[1]+.035]])
   if not j:continue
   for a,b in [(0,1),(1,3),(3,2),(2,0)]:
    f=4*(j-1);ff+=[[f+a,f+b,f+b+4],[f+a,f+b+4,f+a+4]]
  q=4*(len(ix)-1);ff += [[0,3,1],[0,2,3],[q,q+1,q+3],[q,q+3,q+2]]
  m=tr.Trimesh(vv,ff);m.fix_normals();assert m.is_volume
  fill=solid(m);v=(fill-o).volume();assert 25<v<100,v
  stat.append(v);out.append(fill)
 return M.batch_boolean(out,md.OpType.Add),stat
def export(o,path):
 assert o.status()==md.Error.NoError
 m=mesh(o);m.export(path);m=tr.load(path)
 print(path.name,round(o.volume(),3),'genus',o.genus(),'connected watertight',m.body_count,m.is_volume,m.is_watertight)
 assert m.is_volume and m.body_count==1 and solid(m).genus()==o.genus()
 return m
def build(s,include_low):
 name='head_'+s;sign=1 if s=='L' else -1
 parent=solid(original(name));tools=cut(name)
 raw=solid(src(s))
 ref=max((parent-M.batch_boolean(tools,md.OpType.Add)).decompose(),key=lambda p:p.volume())+toe(sign)
 error=(ref-raw).volume()+(raw-ref).volume()
 print('match',s,error)
 assert error<.15
 q=max((parent-M.batch_boolean(tools[:3],md.OpType.Add)).decompose(),key=lambda p:p.volume())+toe(sign)
 assert ref.genus()==q.genus()+5
 export(q,D/f'undo_{s}.stl')
 up,stat=upper(q,s);no_top=q+up
 export(no_top,D/f'crown_{s}.stl')
 print((up-q).volume(),stat)
 assert no_top.genus()==q.genus()-6
 if not include_low:return
 low=solid(tr.load(D/f'lower/added_{s}.stl'))
 m=no_top+low
 export(m,D/f'stock_{s}.stl')
 r=dict(remade_error_mm3=error,pre_mm3=raw.volume(),manual_mm3=q.volume()-ref.volume(),upper_mm3=sum(stat),top_slots=stat,lower_mm3=m.volume()-no_top.volume(),total_mm3=m.volume(),lost_mm3=(raw-m).volume(),genus=[j.genus() for j in [ref,q,no_top,m]])
 print(r);(D/f'stock_{s}.json').write_text(json.dumps(r,indent=1))
if __name__=='__main__':
 for s in 'LR':build(s,'--full'in sys.argv)
