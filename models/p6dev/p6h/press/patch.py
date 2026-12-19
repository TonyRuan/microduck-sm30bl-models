from fit import *
if __name__=='__main__':
 code=(root.parent/'raw/legacy.py').read_text().replace('class Controller:',"""CORRECTION=np.load(H/'data/press.npy')
class Controller:""").replace("self.seq=U['swing'].copy();",f"self.seq=U['swing'].copy();self.seq[:,2]+={float(sys.argv[2])}*RAD*np.interp(np.arange(len(self.seq)),[14,24,30,38],[0,1,1,0]);").replace('  self.t+=1','''  if k=='rise' and 40<=i<92 and not self.abort:u=u+CORRECTION[i-40]
  if self.abort:u=d.qpos[7:].copy()
  self.t+=1''')
 (R.parent/'recovery.py').write_text(code)
 x=np.load(root/'fit.npz')['X'][int(sys.argv[1])] if sys.argv[1].isdigit() else np.load(root/sys.argv[1])
 np.save(R.parent/'data/press.npy',action(x)[:52])
