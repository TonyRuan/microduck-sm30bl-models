from right import *
def custom(dx):
 u=tuned(10580)
 u[:,0]+=RAD*dx*np.interp(np.arange(100),[12,15,20,24],[0,1,1,0])
 return u
def test(dx):
 u=custom(dx);k='fr'
 for i in [23]+list(range(15,23)):ver((k,i,dx,u))
if __name__=='__main__':
 for arg in sys.argv[1:]: test(float(arg))
