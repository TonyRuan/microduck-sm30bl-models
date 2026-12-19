from train_brake import *
if __name__=='__main__':
 args=read('runref457.json')
 params=[np.zeros(15)]+[np.array(a[t]) for a in args[1::3] for t in ('win','W')]
 cases=[(.38,0),(-.23,0),(.32,23),(-.21,45),(.36,346),(-.205,66),(.1,226),(-.13,413)]
 with Pool(4,initializer=init) as pool:
  res=np.asarray(pool.map(trial,[(w,x,y)for w in params for x,y in cases],chunksize=1)).reshape(len(params),len(cases),5)
  score=res[:,:,0].mean(axis=1)+.1*np.linalg.norm(params,axis=1)-6*res[:,:,1].mean(axis=1)
  print(np.column_stack((np.arange(len(params)),score.round(1),res[:,:,1].astype(int))))
  b=int(score.argmin());save('reflex.json',dict(W=params[b],selected=b,score=score,dev=cases))
  print('chosen',b,params[b])
  for w in [params[0],params[b]]:
   vv=np.r_[np.arange(0.2,.451,.025),np.arange(-.125,-.36,-.025)]
   print(np.column_stack((vv,np.array(pool.map(trial,[(w,x,0)for x in vv])))).round(3))
