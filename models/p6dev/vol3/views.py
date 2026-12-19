from place import *
import base64,io
from render import draw
from PIL import Image
V=D/'views';V.mkdir(exist_ok=True)
def getpath(f):return V/(f.stem+'_'+sha(f)[:10]+'.json')
def makeviews(k,f):
 dst=getpath(f)
 if dst.exists():return
 m0=original(k);m1=tr.load(f)
 meshes=[m0,m1];c='#42ab99'
 side=-1 if ('right' in k or k.endswith('_R')) else 1
 a=[.45,.88*side,.67]
 if k.startswith('F0'):a=[.76,-.84,.69 if k.startswith(('F01','F02'))else 2.4]
 if k in ['neck_front','neck_rear']:a=[1.5*(1 if 'front'in k else -1),.5,.35]
 if k in ['head_L','head_R','body_L','body_R']:a=[.25,.93*side,.53]
 if k in ['face']:a=[1,.26,.28]
 if k in ['lower_bill','head_carrier','trunk'] or 'foot'in k:a=[.36,.58,1.33]
 if k in ['rear_tray']:a=[-.84,-.65,.74]
 def jpeg(m,b,col):
  b64=io.BytesIO()
  img=draw(m,b,col,size=(840,528))
  img.save(b64,format='JPEG',quality=89,optimize=True)
  return base64.b64encode(b64.getvalue()).decode()
 def sections(m):
  x=md.Manifold(md.Mesh64(np.array(m.vertices,order='C'),np.array(m.faces,dtype='uint64',order='C')))
  if x.status()!=md.Error.NoError:
   raise ValueError(k)
  return x
 shp=list(map(sections,meshes))
 lo,hi=np.stack([m.bounds for m in meshes]).transpose((1,0,2))
 lo=lo.min(0);hi=hi.max(0)
 def series(ax):
  idx=[(ax+1)%3,(ax+2)%3,ax]
  s=[x.transform(np.eye(3,4)[idx])for x in shp]
  def polygon(p,h):return [np.round(q,3).tolist() for q in p.slice(h).simplify(.029).to_polygons()]
  return [[[round(float(h),3)],polygon(s[0],h),polygon(s[1],h)]for h in np.linspace(lo[ax]+.007,hi[ax]-.007,39)]
 data=dict(b=[lo.tolist(),hi.tolist()],seq=list(map(series,range(3))),img=[[jpeg(m,b,col)for m,col in zip(meshes,['#a2afbb',c])]for b in [a,(-np.array(a)).tolist()]])
 dst.write_text(json.dumps(data,separators=(',',':')))
 print(k,int(dst.stat().st_size/1024),'kB',flush=True)
if __name__=='__main__':
 for k,f in sorted(parts().items()):
  try:makeviews(k,f)
  except Exception as e:print('FAIL',k,repr(e))
