from proxy import *
def profile(g,xml,path,side,label,U):
 i=g.joints.index(side+'_ankle');b=g.anchors[i]
 link=xml.find('.//body[@name="'+side+'_ankle_link"]')
 floor=surf(xml.find('.//asset/mesh[@name="floor_'+side+'_ankle_link"]'))
 shell=xml.find('.//asset/mesh[@name="'+side+'_foot_shell"]');pad=tm.load(path/shell.get('file')).vertices*arr(shell,'scale')*1000
 dots=link.findall('geom[@class="sole_contact"]');p=np.array([arr(x,'pos')for x in dots])*1000
 r=np.array([arr(x,'size')for x in dots])*1000
 def sup(v):return np.concatenate([(v@q.T).max(0)for q in np.array_split(U,16)])
 z=np.vstack([v for _,j,v,_ in g.raw if j==i+1])-b;x=z[ConvexHull(z).vertices]
 pa=pad[ConvexHull(pad).vertices]
 V=sup(x);F=sup(floor);P=sup(pa);R=(p@U.T+r).max(0)
 combined=np.maximum.reduce([F,P,R]);delta=combined-V
 print(side,label,'proxyMinusCAD',delta.min(),delta.max(),'minZsupport',V[-1],F[-1],P[-1],R[-1],'maxZsupport',V[-2],F[-2],P[-2],R[-2])
 return combined
if __name__=='__main__':
 n=2048;i=np.arange(n);z=(2*i+1.)/n-1;az=np.pi*(3-5**.5)*i;d=np.sqrt(1-z*z);U=np.column_stack((np.cos(az)*d,np.sin(az)*d,z));U=np.vstack((U,[0,0,1],[0,0,-1]))
 prev={}
 for path in (G,H):
  g=Guard(path/'seat.xml',exact=True);xml=ET.parse(path/'seat.xml')
  for side in ('left','right'):
   q=profile(g,xml,path,side,path.parents[1].name,U)
   if side in prev:print('combined change min/max',min(q-prev[side]),max(q-prev[side]))
   prev[side]=q
