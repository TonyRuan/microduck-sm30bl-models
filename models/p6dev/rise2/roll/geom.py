from base import *
sys.path.append('/tmp/microduck-cad-env/lib/python3.12/site-packages')
sys.path.insert(0,str(P/'geom'))
from cadcheck import Guard
if __name__=='__main__':
 g=Guard(P/'simulation/seat.xml');stage=sys.argv[1];stride=int(sys.argv[2])
 result=[]
 for i in range(1,16):
  p=B/(stage+'_q'+str(i)+'.npy')
  if not p.is_file():continue
  q=np.load(p);a=g.audit(q[::stride],ground=False)
  print(i,a['clashes'],{k:[min(v)*stride,max(v)*stride]for k,v in a['hits'].items()},flush=True)
  result.append(dict(index=i,stride=stride,report=a))
 save(B/(stage+'_cad.json'),result)
