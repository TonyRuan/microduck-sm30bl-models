from soften import *
def models():
 y=np.load('soft.npz')
 v=y['ys'][:,:,0];ix=np.argsort(v.mean(1)+.33*v.max(1))[:12]
 return {'old':S,'avg':soft(S,y['mean']),**{'q'+str(i):soft(S,y['xs'][i])for i in ix}}
if __name__=='__main__':
 items=models()
 with Pool(5,initializer=init)as pool:z=np.array(pool.map(evalbatch,[(i,list(items.values()))for i in range(len(J))],chunksize=1))
 for i,(k,u)in enumerate(items.items()):
  v=z[:,i];a=v[v[:,5]<-.86];s=a[a[:,3]<.01]
  print(k,len(a),len(s),sum(v[:5,3]>.01),round(a[:,1].mean()),round(max(v[:5,1])),round(s[:,4].mean(),1),round(max(v[:5,4]),1),round(np.max(np.abs(np.diff(u,axis=0)))/RAD,2))
 np.savez('softpick',z=z,names=list(items),u=list(items.values()))
