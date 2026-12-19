from bounce import *
from optimize import pulse
t=Rig(build(B10,3000.,3.,19.),settle=6.)
x=np.load(D/'k30.npz')['x']
for rate in [240.,120.]:
 u=pulse(t,x,rate)
 cmd=np.tile(np.concatenate([u,np.tile(t.ctrl,(160,1))]),(3,1))
 r=t.run(cmd,exact=True,name='multi'+str(int(rate)))
 print(rate,[(round(e['start_ms']),round(e['rise_mm'],3))for e in r['events'] if e['rise_mm']>.05],r['out_deg'],r['max_mm'],r['end_tilt_deg'],r['end_mm'])
