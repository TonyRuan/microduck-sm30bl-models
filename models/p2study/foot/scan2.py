from scan import *
if __name__=='__main__':
 rng=np.random.default_rng(4421)
 configs=[(round(x,2),round(z,2),round(d,2),round(a,2),round(shape,2))for x,z,d,a,shape in zip(rng.uniform(-17,3,240),rng.uniform(.8,3,240),rng.uniform(2.1,5.5,240),rng.uniform(.65,.985,240),rng.choice([1.,1.5,2.],240))]
 configs+=list(product([-16,-14,-12,-10,-8,-6,-4,-2,0,2],[1.4,1.8,2.2,2.6],[2],[.97],[2]))
 with mp.Pool(2,initializer=init)as w:
  for r in w.imap(quick,configs):
   print(json.dumps(r),flush=True)
