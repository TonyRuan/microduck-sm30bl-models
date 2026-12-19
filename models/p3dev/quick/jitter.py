from rank import *
if __name__=='__main__':
 name=sys.argv[1];base=np.array(read(D/'B5.json')['parameters'])
 params=[base]
 for k,arr in {5:[.0198,.021,.0225,.0235],19:[.019,.0205,.023,.024],25:[28,33,35],30:[.24,.30,.37],4:[.275,.30],2:[6.65,7.0],3:[.42,.94],28:[-.85,-1.],21:[.185,.20]}.items():
  for a in arr:
   x=base.copy();x[k]=a;params.append(x)
 with mp.Pool(3,initializer=start)as pool:
  winners=rank(params,pool,name,16.,[(0,1.),(-10,1.)])
  print([v['name']for v in winners[:6]])
