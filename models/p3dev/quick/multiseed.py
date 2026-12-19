from rank import *
if __name__=='__main__':
 n=float(sys.argv[1]);prefix=sys.argv[2]
 scenarios=[(-10,1.,8775),(-10,1.,8785),(-10,1.,8786),(0,1.,8765),(10,1.,8775),(5,.9,8770)]
 opts=pool_unique(sys.argv[3:])
 rows=[]
 with mp.Pool(3,initializer=start)as pool:
  result=pool.imap(fast,[(x,n,l,r,seed)for x in opts for l,r,seed in scenarios])
  for i,x in enumerate(opts):
   yy=[next(result) for scene in scenarios]
   ss=[judge(y,n,l,r) for y,(l,r,seed) in zip(yy,scenarios)]
   loss=np.max(ss)+np.mean(ss)+ss[3]
   name=prefix+str(i)
   pack(x,name)
   print(name,round(loss,3),' | '.join(' '.join('%.3f'%y[k]for k in 'dx dy sat rip'.split())for y in yy),flush=True)
   rows.append(dict(name=name,x=x,loss=loss,cases=scenarios,yy=yy));save(D/(prefix+'.json'),sorted(rows,key=lambda q:q['loss']))
