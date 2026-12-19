import sys,json,multiprocessing as mp
from pathlib import Path
import top
sys.path.insert(0,str(Path(__file__).resolve().parent/'study/simulation'))
from verify import D,O,save,read,run
def variant(v,prof):
 z=read(D/'tuned.json');z['parameters']=json.loads(v['ctrl']);z['period_s']=z['parameters'][0];save(D/(prof+'.json'),z)
if __name__=='__main__':
 opt=top.load('recovery')
 for i,prof in [(122,'timed5'),(84,'timed10')]:
  variant(next(v for v in opt if v['id']==i),prof)
 jobs=[('balance',a,r,t,.75,0,0) for a in ['timed5','timed10']for r,t in [(1,0),(1,5),(1,10),(.9,5),(.85,0)]]
 with mp.Pool(5)as w:res=w.map(run,jobs)
 save(O/'timed_tests.json',res)
