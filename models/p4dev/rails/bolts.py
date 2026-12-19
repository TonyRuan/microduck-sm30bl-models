from models import *
def axis_pin(r,h,n,a,b):return pin(r,np.array(h),n,a,b)
def bolt(h,n,l):
 return axis_pin(1.5,h,n,-l,.02)+axis_pin(2.85,h,n,0,1.65)
def nut(h,n):
 t=tm.geometry.align_vectors([0,0,1],n);t[:3,3]=h-2.4*n
 return md.Manifold.cylinder(2.4,5.5/np.sqrt(3),5.5/np.sqrt(3),6).transform(t[:3].tolist())-axis_pin(1.5,h,n,-2.5,.1)
def spacer(h,n,l,r):return axis_pin(r,h,n,0,l)-axis_pin(1.6,h,n,-.1,l+.1)
def gen():
 for k in padx:
  for a,(x,z) in enumerate(anchors(k)):
   yield f'{k}_20_{a}',bolt([x,y2,z],ydir,20),7.85
   yield f'{k}_nut_{a}',nut(np.array([x,y1-9,z]),ydir),7.85
 for j,z in enumerate((zc-6,zc+6)):
  yield f'hip_25_{j}',bolt([xf+17,yf,z],xdir,25),7.85
  yield f'hip_spacer_{j}',spacer([xf,yf,z],xdir,10,2.75),2.7
  yield f'hip_8_{j}',bolt([xf,yf,z],xdir,8),-7.85
 yield 'rear_25',bolt([xb,yb+11,zb],ydir,25),7.85
 yield 'rear_spacer',spacer([xb,yb,zb],ydir,6,2.75),2.7
 yield 'rear_14',bolt([xb,yb,zb],ydir,14),-7.85
def collect(dst):
 rows=read(dst/'print_mass.json'); old=0.;new=0.
 for s in 'LR':
  mats=[]
  for key,b,d in gen():
   q=b if s=='L'else b.mirror([0.,1,0])
   m=asmesh(q);mg=m.volume*d*.001
   if d>0:mats.append(m);new+=mg
   else:old-=mg
   rows.append(dynamic('rocker_'+s+'_'+key,m,mg))
  tm.util.concatenate(mats).export(dst/f'bolts_{s}.stl')
 save(dst/'mass.json',rows);print('hw',old,new,new-old,'mass all',sum(a['mass_g']for a in rows))
if __name__=='__main__':collect(D/sys.argv[1])
