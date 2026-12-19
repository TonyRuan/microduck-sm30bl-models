from eval5 import *
def assess(x):
 a=evaluate([x],lim=11)
 q=a[-1]
 return np.r_[x,q[[8,9,10,11,16,18,19,20,21,22]],a[:,:7].max(axis=0),np.max(a[:,10]),np.max(a[:,11])]
if __name__=='__main__':
 rng=np.random.default_rng(107)
 x=rng.uniform([39,85,30,-84,-50,-47,-42],[55,220,62,-36,70,11,44],(410,7))
 x[:,0]=np.rint(x[:,0])
 x[:55,2:5]=np.array([58,-79,61])
 x[55:125,2:5]=np.array([55,-25,51])
 x[125:180,2:5]=np.array([58,-38,-41])
 with Pool(3,initializer=restore)as p:
  y=np.array(list(p.imap(assess,x,chunksize=2)));np.save('bridges',y)
  print('top');bad=np.maximum(y[:,17]-8,0)*10+y[:,21]*21+np.maximum(y[:,23]-260,0)*.1
  score=y[:,9]+.7*y[:,7]-.35*abs(y[:,8])-bad
  for q in y[np.argsort(-score)[:12]]:print(np.round(q,1))
