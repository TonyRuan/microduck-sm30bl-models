from build import *
import multiprocessing as mp
sys.path.insert(0,str(O))
from verify import run,worker
if __name__=='__main__':
 v=top.load('full_lite_plain0')[31]
 export(S/'simple.xml',dict(v,off=3),'pose')
 export(S/'simple.xml',dict(v,t=-14,h=-10,a=4,n=0,p=-14),'bias')
 jobs=[(k,'full_control',1,0,.75,0,0)for k in ('bias','pose')]+[('balance','timed5',1,5,.75,0,0),('balance','timed10',1,10,.75,0,0)]
 with mp.Pool(4)as w:data=w.starmap(run,[(j,True)for j in jobs])
