from rank import *
def calc_ref():
 rates=[]
 for j in range(8):
  z,t=loadtrace(j);rates.append(np.c_[gravity(t)[:,0],t[:,26]])
 return np.mean(rates,0)[60:119]
def choose(tag):
 f=np.load('ranks.npz')
 x=f['x'][np.flatnonzero(f['tags']==tag)[0]]
 return (P@x.reshape(7,5))*RAD*W
if __name__=='__main__':
 gains=[.08,.02,.16,.010,.45]
 np.savez('brace',adjustment=choose(int(sys.argv[1])),reference=calc_ref(),gains=gains)
