from prepare import *
base=H/'legacy.py'; code=base.read_text().replace('P6C IMU','P6H IMU').replace("class Controller:",'''CORRECTION=np.load(H/'data/press.npy',allow_pickle=False)
class Controller:''').replace("   self.info['turn_start']=self.t;self.seq=U['swing'].copy();self.trim=False;self.slow=False","""   self.info['turn_start']=self.t;self.seq=U['swing'].copy();self.trim=False;self.slow=False
   # Keep the ankle cable exit away from the tray during the tuck.
   t=np.arange(len(self.seq))
   self.seq[:,2]+=7.*RAD*np.interp(t,[14,24,30,38],[0,1,1,0])
   self.seq[:,1]+= (6. if g[2]>-.22 else 4.)*RAD*np.interp(t,[19,27,33,41],[0,1,1,0])
""").replace('  self.t+=1','''  if k=='rise' and 40<=i<92 and not self.abort:u=u+CORRECTION[i-40]
  if self.abort:
   u=self.base.copy()
   measured=d.qpos[12:17]
   u[5:10]=measured+np.clip(u[5:10]-measured,-1.5*RAD,1.5*RAD)
  self.t+=1''')
(H/'recovery.py').write_text(code)
