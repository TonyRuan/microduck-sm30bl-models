from floor import *
def evaluate(ids=[75,0,10],mods=None):
  ts=np.arange(480,901,3)
  vec=profile(ts,500,611,735,825)
  xx=np.array([source(i)[ts] for i in ids]);q=xx.reshape(-1,22)
  for mod in mods:
    ds=np.array(mod,dtype=float);y=xx.copy()
    y[:,:,7:7+len(ds)]+=np.radians(ds)[None,None,:]*vec[None,:,None]
    y=y.reshape(-1,22)
    h=gaps(y)
    z=left_z(y);lim=np.degrees(np.minimum(y[:,7:12]-g.lim[:5,0],g.lim[:5,1]-y[:,7:12])).min(0)
    print(str(mod),'gap',round(float(h.min()),2),int((h<0).sum()),'floor',round(float(z.min()),2),g.names[z.min(0).argmin()],'margins',np.round(lim[:3],1),flush=True)
if __name__=='__main__':
  evaluate(mods=[[0],[0,0,-14],[0,0,-16],[0,0,-18],[6.5,-7],[6.5,7],[-11],[-10,0,-4],[-8,0,-6],[-6,0,-8],[-4,0,-10],[0,0,-10,5],[4,0,-8],[2,0,-10],[0,0,-8,10],[0,0,-6,14]])
