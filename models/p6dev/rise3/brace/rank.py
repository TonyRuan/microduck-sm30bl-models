from tune import *
def shortjob(job):
 idx,xs=job;m,p,d=loadinit(idx);step(m,p,d,R0[:29])
 out=[]
 for x in xs:
  u=shape(x);z,t,q=step(m,p,copy.copy(d),u[29:103]);g=gravity(t)
  peak=np.convolve(z[:,6],np.full(5,.2),'valid').max()
  out.append([peak,z[:,:4].max(),z[:,8].max(),z[:,11].max(),g[41,0],t[41,26],g[-1,0],t[-1,26],g[-1,1],z[:,10].sum(),np.abs(np.diff(u[28:66],axis=0)).max()/RAD])
 return out
def scores(y):
 h,p,s,o,a,v,b,w,r,e,d=np.moveaxis(y,-1,0)
 fail=(abs(b-.21)>.11)|(abs(w)>1)
 score=60*abs(a+.3)+3*abs(v+2.6)+100*abs(b-.21)+5*abs(w)+10*abs(r)+50*fail+.09*h+.22*np.maximum(0,h-90)+4*np.maximum(0,p-1.)+2*np.maximum(0,s-8.2)+3*np.maximum(0,d-7.4)+np.maximum(0,o+.14)*200
 return score.mean(1)+.32*score.max(1)
def present(y,tags):
 scores0=scores(y)
 for i in scores0.argsort()[:12]:
  h,p,s,o,a,v,b,w,r,e,d=y[i].T
  print(tags[i],round(scores0[i],2),len(h), 'failed',sum(abs(b-.21)>.12),'head',np.percentile(h,[50,90,100]).round(1),'stop',round(p.max(),2),'err',round(abs(a+.3).max(),2),round(abs(b-.21).max(),2),'step',round(d.max(),1))
if __name__=='__main__':
 f=np.load('search.npz');y=f['y'];x=f['x'];s=y[:,:,0].mean(1)+.38*y[:,:,0].max(1)
 tags=np.unique(np.r_[s.argsort()[:13],np.argsort(y[:,:,1].mean(1))[:7],np.argsort(y[:,:,4].max(1))[:3],len(x)])
 x=np.vstack([x,f['mean']])[tags]
 jj=[0,2,8,20,26,28,64,149,128,7,39,49,50,104,82,111,115,63]
 jj=[j for j in jj if j in inds]
 with Pool(3)as pool:
  y=np.array(pool.map(shortjob,[(j,x)for j in jj],chunksize=1)).transpose(1,0,2)
  present(y,tags);np.savez('ranks',ids=jj,y=y,tags=tags,x=x)
