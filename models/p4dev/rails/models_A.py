from base import *
from shapely.geometry import LineString, Point, Polygon, box
from shapely.ops import unary_union
from shapely import affinity
import elbow,hashlib,subprocess
p=elbow.rails()
yc=p['rail_offset_y'];thick=8
y1=yc-thick/2; y2=yc+thick/2
xf=27.858948; yf=47.5; zc=208.447952
xb=-57.333333333;yb=46.888888889;zb=211.555555556
padx={'front':41.,'back':-47.}
xdir=np.array([1.,0,0]);ydir=np.array([0.,1.,0]);zdir=np.array([0.,0,1.])
def bar(pts,w):
 return LineString(pts).buffer(w*.5,quad_segs=10)
def extrude(g,z,h):
 # shapely exterior oriented CCW
 g=Polygon(g.exterior.coords,[a.coords for a in g.interiors])
 from shapely.geometry.polygon import orient
 g=orient(g,1.)
 pol=[np.array(a.coords[:-1]) for a in [g.exterior,*g.interiors]]
 return md.CrossSection(pol).extrude(h).translate([0,0,z])
def xz(g,yl,yh):return extrude(g,-yh,yh-yl).rotate([90,0,0])
def anchors(k):
 c=padx[k];return [(c-15.,zc-6.),(c+15.,zc-6.),(c+(-15. if k=='front' else 15.),zc+6.)]
def key(k,extra):
 c=padx[k];return bar([(c-3,zc),(c+3,zc)],4+extra*2)
def brace():
 a0=xf+10;top=y1-10
 parts=[box(a0,42,a0+7,58),box(xb-5.5,yb+6,xb+15,yb+11),
    bar([(a0+3.5,54),(41.,top+2.)],9),bar([(-47.,56),(-47.,top+2.)],9),
    bar([(-47.,61.),(41.,top+2)],6.6),bar([(-47.,top+2),(41.,top+2.)],6.6)]
 for c in padx.values():parts.append(box(c-20,top,c+20,y1))
 block=extrude(unary_union(parts),zc-11.5,23.)
 for z in (zc-6,zc+6):block-=pin(1.73,np.array([0,yf,z]),xdir,a0-1,a0+10)
 block-=pin(1.75,np.array([xb,0,zb]),ydir,yb+5,yb+13)
 block-=pin(3.5,np.array([xb,0,zb]),ydir,yb+11,y1+1)
 for k in padx:
  for x,z in anchors(k):block-=pin(1.75,np.array([x,0,z]),ydir,top-3,y1+1)
  block-=xz(key(k,.3),y1-2.35,y1+1)
 return block
def arc(k):
 c=padx[k];s=1 if k=='front'else -1
 ctr=np.array(p['rails']['L_'+k])[:,[0,2]]
 roots=np.array([[c-s*15,zc-6],[c+s*15,zc-6],[c+s*15,zc+6]])
 ends=ctr[[0,len(ctr)//2,-1]]
 mids=.475*roots+.525*ends
 parts=[bar(ctr,10.),box(c-20.,zc-11.5,c+20.,zc+11.5)]
 for i in range(3):parts.append(bar([roots[i],ends[i]],[8.,7.,7.][i]))
 parts.extend([bar(mids,5.5),bar([mids[0],ends[1],mids[2]],5.2)])
 g=unary_union(parts).buffer(2.1,quad_segs=8).buffer(-2.1,quad_segs=8).simplify(.003)
 b=xz(g,y1,y2)+xz(key(k,0),y1-2,y1+.1)
 for x,z in anchors(k):b-=pin(1.73,np.array([x,0,z]),ydir,y1-4,y2+2)
 return b
def printfn(m,side,k):
 t=np.eye(4)
 if k!='yoke':
  # Z+ of part on bed is inward Y
  a=np.pi/4-np.arctan2(*np.subtract(np.array(p['rails'][side+'_'+k])[-1,[2,0]],np.array(p['rails'][side+'_'+k])[0,[2,0]]))
  b=np.cos(a);c=np.sin(a);d=1 if side=='L' else -1
  t[:3,:3]=[[b,0,-c],[d*c,0,d*b],[0,-d,0]]
 v=m.copy().apply_transform(t)
 t[:3,3]-=v.bounds[0]
 v.apply_translation(-v.bounds[0]);return v,t
wasm=Path('/tmp/microduck-slicer-cj4j/wasm')
def sha(f):return hashlib.sha256(f.read_bytes()).hexdigest()
def sliceone(dst,k):
 out=dst/'checks'/f'{k}.json';src=dst/'print'/f'{k}.stl'
 pf='face15'if not k.endswith('yoke')else 'flat25'
 if out.is_file() and read(out)['sha256']==sha(src):return read(out)
 z=subprocess.run(['node',str(R/'p3dev/main/slice.mjs'),str(wasm/'package/dist'),str(wasm/'defs'),'frame',k,pf,str(src.parent)],capture_output=True,text=True)
 if z.returncode:raise RuntimeError(z.stderr[-500:])
 v=json.loads(z.stdout);assert v['sha256']==sha(src);save(out,v)
 return v
def dynamic(key,m,mg):return dict(key=key,com_cad_mm=m.center_mass,unit_inertia_m2=m.moment_inertia/m.volume*1.e-6,mass_g=mg)
def output(dst,sl=False):
 for sub in ('cad','print','checks'):(dst/sub).mkdir(exist_ok=True,parents=True)
 rows=[]
 for k,b in [('yoke',brace()),('front',arc('front')),('back',arc('back'))]:
  for s in 'LR':
   src=b if s=='L'else b.mirror([0.,1,0])
   keyname='rocker_'+s+'_'+k
   q=asmesh(src.simplify(0.0002));p1=dst/'cad'/f'{keyname}.stl';q.export(p1);m=tm.load(p1)
   v,t=printfn(m,s,k);p2=dst/'print'/p1.name;v.export(p2);v=tm.load(p2)
   print(keyname,'ext',v.extents.round(2),'ok?',m.is_volume,m.body_count,v.is_volume,v.body_count,'solidg',round(v.volume*1.27e-3,2),flush=True)
   assert m.is_volume and v.is_volume and m.body_count==v.body_count==1
   if sl:
    j=sliceone(dst,keyname)
    print('mass',round(j['mass'],2),j['skips'],flush=True)
    d=dynamic(keyname,m,j['mass'])
    d.update(print_sha256=sha(p2),cad_sha256=sha(p1),print_transform=t,print_extents=v.extents)
    rows.append(d)
 if sl:save(dst/'print_mass.json',rows)
 save(dst/'profile.json',p)
if __name__=='__main__':output(D/sys.argv[1],len(sys.argv)>2)
