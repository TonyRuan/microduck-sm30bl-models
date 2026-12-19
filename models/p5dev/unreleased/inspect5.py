from fast import *
m=load()
def details(m,d):
 cen=d.subtree_com[1];print('z',round(d.qpos[2]*1000),'com',np.round(cen*1000),'up',np.round(fwd(d.qpos[3:7]),3))
 print('body',[(m.body(i).name,((d.xpos[i]-cen)*1000).round(1).tolist())for i in range(1,9)])
 print('foot', [np.round((d.site(i+'_sole').xpos-cen)*1000,1)for i in ('left','right')])
 print('contacts',[(m.geom(t.geom[1]).name,np.round((t.pos-cen)*1000,0).tolist())for t in d.contact if t.geom[0]==0][:9])
if __name__=='__main__':
 for s in ['prone','back','left','stand']:
  d=setup(m,s);r=np.empty((20,8))
  for _ in range(100):fast(m,d,d.ctrl.copy(),r)
  print(s);details(m,d)
