from verify import *
sys.path.append('/tmp/microduck-cad-env/lib/python3.12/site-packages')
from cadcheck import Guard
g=Guard(P6/'simulation/balance.xml')
a=np.zeros((31*18,15));a[:,0]=np.repeat(np.arange(-15,16),18)*RAD;a[:,1]=np.tile(np.arange(5,23),31)*RAD
y=g.audit(a)
s=np.zeros(len(a),int)
for k,v in y['hits'].items():
 print(k,min(v),max(v))
 if 'trunk'in k or 'body_L'in k:s[v]=1
for j,z in enumerate(s.reshape(-1,18)):print(j-15,''.join('·x'[w] for w in z))
