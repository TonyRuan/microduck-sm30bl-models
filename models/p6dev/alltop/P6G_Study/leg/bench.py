from extract import *
GRID={'thigh':[1.07,1.21,.97],'foot':[1.41,1.33,1.19],'shin':[1.49,1.39,1.27]}
STEPS={'thigh':['25','32','42','60','70'],'foot':['12','14','15','22','s21'],'shin':['50','55','60','65','78']}
def test(n,steps=None):
 kind=n.split('_')[1]
 assert len(np.load(D/'robust'/(n+'.npz'))['rho'])==48
 tags=[]
 for s in steps or STEPS[kind]:
  tag='R'+s
  if make(n,tag,int(s.lstrip('s'))*.01,minarea=70 if s.startswith('s') else 36):tags.append(tag)
 for h in GRID[kind]:
  assess(n,'RP6F',h)
  for tag in tags:
   d=assess(n,tag,h)
   assert d['omitted']==0,d
if __name__=='__main__':
 for n in sys.argv[1:]:test(n)
