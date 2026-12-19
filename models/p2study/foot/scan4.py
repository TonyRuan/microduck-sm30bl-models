from scan import *
if __name__=='__main__':
 configs=list(product([-16,-14,-12,-10],[2.,2.5,3.],[3.,4.,5.,6.],[.97],[1],[-8.,-16.,-18.]))
 configs+=list(product([-4.,-8.],[2.,2.5,3.],[3.,4.,5.],[.97],[2],[-8.,-16.]))
 with mp.Pool(2,initializer=init)as w:
  for r in w.imap(quick,configs):
   print(json.dumps(r),flush=True)
