"""Restore nine native lower grille slots, maintaining the split (mm). Research stock only."""
from check import *
def fill(side):
 sign=1 if side=='L' else -1
 g=geo(side)
 samples=[]
 for x in (84.,85.,87.,89.,90.,92.,95.,98.,100.):
  for y in (5.,16.,28.,39.):
   t=[a.position[2] for a in g.ray_cast([x,sign*y,345],[x,sign*y,350])]
   if len(t)==2 and abs(t[1]-t[0]-2.4)<.005:samples.append([x,*t])
 slope,intercept=np.polyfit(np.array(samples)[:,0],np.array(samples)[:,1:],1)
 # 0.016 mm setback isolates new stock from the tessellation straddling the lip.
 lo=.015 if side=="L" else -.375
 hi=48.95 if side=='L' else -49.25
 # derive the exact native slot contours and trim by half shell seam.
 holes=sl(world(src('bottom_head_shell')),347).intersection(s.box(79,-64,101,64))
 slots=[s.Polygon(h) for h in holes.interiors];assert len(slots)==9
 seam=s.box(83,min(lo,hi),101,max(lo,hi))
 dims=[z.intersection(seam) for z in slots]
 dims=sorted([z for z in dims if z.area],key=lambda x:abs(x.centroid.y))
 assert len(dims)==5
 x0,x1=83.9,99.85
 f=box([x0,min(lo,hi),0],[x1,max(lo,hi),2.368]).transform(np.array([[1.,0,0,0],[0,1.,0,0],[slope[0],0,1.,intercept[0]+.016]]))
 fn=D/f'added_{side}.stl';tri(f).export(fn);f=manifold(tr.load(fn))
 total=g+f;net=f-g
 hv=sl(total,347).intersection(s.box(84.1,min(lo,hi),99.65,max(lo,hi)))
 assert hv.is_valid and hv.area > (99.65-84.1)*abs(hi-lo)-.01
 mm=tri(total)
 import io
 test=tr.load(io.BytesIO(mm.export(file_type='stl')),file_type='stl')
 assert test.is_volume and test.body_count==1
 assert (g.genus()-total.genus())==4
 rec=dict(original_genus=g.genus(),restored_genus=total.genus(),native_slots_bb=[x.bounds for x in dims],added_mm3=net.volume(),overlap_mm3=(f^g).volume(),plane=[slope.tolist(),intercept.tolist()],slab_mm=2.368)
 return rec
if __name__=='__main__':
 r={}
 for k in 'LR':
  r[k]=fill(k);print(k,r[k])
 (D/'fill.json').write_text(json.dumps(r,indent=2))
