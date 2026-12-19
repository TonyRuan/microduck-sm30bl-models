from init import *
sys.path.insert(0,str(S))
from bench import trial
from multiprocessing import Pool
if __name__=='__main__':
 jobs=[('balance',p,60,dict(lag=l)) for l in [0,5,10,-5,-10]for p in ['i10','i28','i45']]
 with Pool(3)as w:
  out=[]
  for a in w.imap(trial,jobs):
   out.append(a);write(D/'p3bend.json',out)
