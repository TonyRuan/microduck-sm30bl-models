import sys
sys.path.insert(0,'P6')
from evaluate import *
from controller import commands
def trial(k):
 l,i=k
 with np.load(D/'initial'/(l+'_land.npz'))as z:commands[l]=z['pick'+str(i)]
 out=D.parent/'landing'
 a=run(dict(case=l,tag=l+str(i)),out)
 print(l,i,a['getup'],round(a['fall']['stop_Nm'],2),round(a['rise']['stop_Nm'],2),round(a['fall']['peak5_head']),round(a['rise']['peak5_head']),flush=True)
if __name__=='__main__':
 jobs=[(p.stem.split('_')[0],i)for p in (D/'initial').glob('*_land.npz')for i in range(len(np.load(p).files))]
 with Pool(5)as pool:pool.map(trial,jobs)
