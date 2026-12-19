from basic import *
def report(f,c):
 U=np.load(f);d,_=start(c)
 z,t=step(d,np.vstack((U,np.tile(st,(108,1)))),True)
 a=ang(t)
 q=t[:,7:22]
 err=np.maximum(m.jnt_range[1:,0]-q,q-m.jnt_range[1:,1])/RAD
 print(f,c,len(U),'max',z.round(3),'stand',round(float(a[-1]),2),'active err',[(i,int(np.argmax(err[:,i])),round(float(err[:,i].max()),3),int(np.count_nonzero(err[:,i]>.01)))for i in range(15)if err[:,i].max()>.009])
 return d,U,t
if __name__=='__main__':
 for f,c in zip(sys.argv[1::2],sys.argv[2::2]):report(f,c)
