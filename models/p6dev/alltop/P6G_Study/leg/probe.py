from extract import *
def options(n):
 dom=Hard(n)
 d=np.load(D/'robust'/(n+'.npz'))
 print(n,len(d['rho']))
 for s in (1,2,4,6,9,12,16,20,25,30,35,40,45,50,55,60,65,70,75,80):
  holes=windows(d,dom,s*.01)
  print(s,len(holes),round(sum(q.area for q in holes)),np.round([q.area for q in holes]).astype(int))
def models(n,steps):
 h=robust_params[n.split('_')[1]][0]
 assess(n,'RP6F',h)
 for s in steps:
  s=str(s).zfill(2)
  if make(n,'R'+s,int(s)*.01):assess(n,'R'+s,h)
if __name__=='__main__':
 if len(sys.argv)==2:options(sys.argv[1])
 else:models(sys.argv[1],sys.argv[2:])
