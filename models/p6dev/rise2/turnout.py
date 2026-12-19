from momentum import *
def pick(i=262):return wave(np.load('impulse.npz')['xs'][i])
def one(i):
 a=jobs[i];m,p,d=begin(a);u=pick();z,t,q=step(m,p,d,u[:104],True);g=gravity(t)
 np.savez('checkdev/'+str(i)+'.npz',qpos=q)
 return dict(i=i,up=g[-1],s0=t[29,:],peak=z[:,3].max(),ix=int(z[:,3].argmax()),seat=z[:,:3].max(),head=max(np.convolve(z[:,6],np.full(5,.2),'valid')),speed=z[:,8].max(),ti=int(z[:,8].argmax()),h=int(z[:,6].argmax()),g=g[::4])
if __name__=='__main__':
 Path('checkdev').mkdir(exist_ok=True)
 with Pool(4)as pool:A=pool.map(one,range(len(jobs)),chunksize=1)
 save(root/'turnout.json',A)
 for x in A:print(x['i'],jobs[x['i']]['case'],np.round([x['up'][0],x['peak'],x['ix'],x['seat'],x['speed'],x['ti'],x['head'],x['h']],2),flush=True)
