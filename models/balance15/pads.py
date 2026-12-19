from scan import *
import scan as s
import top,xml.etree.ElementTree as E
from select_best import params
def vec(a):return ' '.join('%.15g'%x for x in a)
def soles(side,x1,x2,l,shift,h):
 for center in [x1,x2]:
  yield np.array([center, (-29+shift)*side, -40.047952-h/2]),np.array([5,l,h])
def component(doc,side,values):
 x1,x2,l,shift,h=values
 sn=['left','right'][side<0]
 b=doc.find(f'.//body[@name="{sn}_ankle_link"]')
 si=b.find('site');a=np.fromstring(si.get('pos'),sep=' ');a[2]-=h*.001;si.set('pos',vec(a))
 z=b.find('inertial');mass=float(z.get('mass'));c=np.fromstring(z.get('pos'),sep=' ')
 r=np.fromstring(z.get('fullinertia'),sep=' ')
 I=r[[0,3,4,3,1,5,4,5,2]].reshape(3,3)
 for i,(p,w) in enumerate(soles(side,*values)):
  p=p*.001;w=w*.001
  dm=np.prod(w)*1200
  I+=np.diag(dm/12*(w@w-w*w))+mass*dm/(mass+dm)*(np.eye(3)*((p-c)@(p-c))-np.outer(p-c,p-c))
  c=(mass*c+dm*p)/(mass+dm);mass+=dm
  E.SubElement(b,'geom',{'name':sn+'_strip_'+str(i),'type':'box','size':vec(w/2),'pos':vec(p),'group':'2','contype':'0','conaffinity':'0','rgba':'.11 .17 .19 1'})
  for j,(a,beta) in enumerate(itertools.product([-1,1],np.linspace(-1,1,8))):
   u=p+np.array([a*(w[0]/2-.00025),beta*(w[1]/2-.00025),-w[2]/2+.00025])
   E.SubElement(b,'geom',{'name':sn+'_sole_extra_'+str(i*16+j),'size':'.00025','pos':vec(u),'class':'sole_contact'})
 z.set('pos',vec(c));z.set('mass',str(mass));z.set('fullinertia',vec(I[[0,1,2,0,0,1],[0,1,2,1,2,2]]))
def path(va):
 if not va:return D.parent/'form15/scene/plain.xml'
 return D/'trials'/('_'.join(map(str,va))+'.xml')
def make(va):
 if not va:return
 doc=E.parse(path(None))
 for mesh in doc.findall('asset/mesh'):mesh.set('file',str((path(None).parent/mesh.get('file')).resolve()))
 for side in [1,-1]:component(doc,side,va)
 E.indent(doc);doc.write(path(va))
def batch(v):
 s.init(file=path(v));rows=[]
 for i,z in enumerate(top.load('full_post_plain4')[:12]):
  r=s.quick(params(z,240));r.update(shape=str(v),idx=int(z['idx']))
  rows.append(r)
 return rows
if __name__=='__main__':
 vals=[None]+list(itertools.product([-14,-19],[17,23,29],[36],[-3,0],[.5,1.,2.]))
 (D/'trials').mkdir(exist_ok=True)
 for v in vals:make(v)
 with mp.Pool(8)as w:rows=sum(list(w.imap(batch,vals)),[])
 s.write('strips',rows)
 for i in sorted(set(r['shape']for r in rows)):
  x=[r for r in rows if r['shape']==i]
  print(i,*np.round(np.median([[v[k]for k in 'dx dy sat rms knee ankle hip roll vmax'.split()]for v in x],0),3))
