from run import *
from train.engine import gravity
def probe(a):
 out=H/'out'/(a+'_new')
 for path in sorted(out.glob('*.npz')):
  z=np.load(path);j=read(path.with_suffix('.json'));starts=[x['t']for x in j['selection'] if x['choice']=='rise']
  if not starts:continue
  i=starts[0]
  q=z['qpos'];X=gravity(q[i*20-1::20]);t=np.convolve(z['touch'][2000:,2],np.full(5,.2),'valid')
  idx=(t.argmax()+2000)//20-i
  if (not j['getup']) or t.max()>150 or path.stem in ['fr2','fb1','ff0','prone0','fb3','left0','ff2','ff5']:
   print(a,path.stem,j['g'],round(j['ratio'],2),j['lag'],round(t.max()),idx,j['getup'],np.round(X[60:131:5,0],2))
if __name__=='__main__':probe('wide');probe('fresh')
