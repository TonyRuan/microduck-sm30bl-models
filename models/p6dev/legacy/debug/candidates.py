from seat import *
from controller import routes,commands
def trial(x):
 k,n=x;v=np.load(here/(k+'_picks.npz'))[n]
 commands[k]=v;routes[k]['rise_start']=len(v)-140;routes[k]['end']=len(v)
 y=run(dict(seat=True,case=k,tag=k+n),here.parent.parent/'testseat')
 print(k,n,y['getup'],y['rise']['stop_Nm'],flush=True)
if __name__=='__main__':
 jobs=[(k,n) for k in sys.argv[1:] for n in np.load(here/(k+'_picks.npz')).files]
 with Pool(5)as p:p.map(trial,jobs)
