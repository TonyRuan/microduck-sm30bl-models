from fit import *
groups=[['back0','right1'],['fl3','prone0'],['fr1','prone1','right3']]
def verify(group):
 f=np.load(group[0]+'.npz');ids=np.argsort(f['y'][:,0])[:8];yy=[]
 for tag in group:
  ca=load(tag);yy.append([test(ca,x,126)for x in f['x'][ids]])
 y=np.array(yy)
 order=np.argsort(y[:,:,0].max(0)+y[:,:,0].mean(0))
 for j in order[:3]:print(group,ids[j],y[:,j,:].round(3),flush=True)
 return ids[order[0]],make(f['x'][ids[order[0]]]),y[:,order[0]]
if __name__=='__main__':
 with Pool(3)as p:out=p.map(verify,groups)
 np.savez('brake',pulses=[s[1] for s in out],ids=[s[0]for s in out])
