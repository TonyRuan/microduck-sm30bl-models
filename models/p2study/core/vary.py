from build import *
from multiprocessing import Pool
sys.path.insert(0,str(L))
def one(w):
 import plates
 plates.POWER=1
 k,edge,z,dy=w
 for side in ('left','right'):plates.make(k,side,31.5,edge,z,dy)
 create(k)
tests=[('m'+str(j),18.,.8,j)for j in (0,4,6,8,10,11)]+[('f'+str(j),18.,0,j)for j in [6,8,10,11]]+[('n'+str(j),19.,1.,j)for j in [8,10]]
if __name__=='__main__':
 if sys.argv[1]=='cad':
  with Pool(4)as w:w.map(one,tests)
 if sys.argv[1]=='test':
  from batch import batch
  for k,*_ in tests:trim(k)
  batch([(w[0],'tuned',2,20,1.,0,.75,0.,0.,8765,False) for w in tests],'shape',7)
