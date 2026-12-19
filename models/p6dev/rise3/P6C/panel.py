from run import *
from train.engine import gravity
def panel(mode):
 out=H/'out'/mode
 for j in read(out/'summary.json'):
  z=np.load(out/(j['tag']+'.npz'));q=z['qpos'];g=gravity(q)
  a=read(out/(j['tag']+'_cad.json'))if (out/(j['tag']+'_cad.json')).exists()else {}
  for i in j['selection']:
   if i['choice']!='roll':continue
   t=i['t']*20-1;st=np.arange(0,84,1)*20+t;st=st[st<len(q)]
   if len(st)<66:continue
   v=g[st];e=q[st,7:]/RAD
   hit=min([min(h)for n,h in a.get('other_hits',{}).items()if 'body_L <> left_roll_pitch' in n and t<min(h)<t+2800],default=t)
   yield j['tag'],i['t'],int((hit-t)/20),np.r_[v[0,2],v[[24,30,33,35,37,38,40,42,45,49,53,60,64],0],v[50,2],e[33,0]/100,e[39,1]/100],v,e
if __name__=='__main__':
 for mode in ['wide_new','fresh_new','old64_new','stalls_new']:
  spans=[]
  for name,t,h,x,*_ in panel(mode):
   if h or (mode=='wide_new' and x[6]>.24):print(name,t,'hit',h,np.round(x*100).astype(int))
   elif not h:spans.append(x)
  print(mode,'bounds',np.round(np.percentile(spans,[0,100],axis=0)*100).astype(int))
