"""Perturbation checks with the recovery waveform kept fixed."""
from validate import *
from multiprocessing import Pool
cases=[('back','fb',.001,None,2.),('fb','fb',.0005,None,2.),('fb','fb',.001,None,1.98),('fb','fb',.001,None,2.02),('fb','back',.001,None,2.)]+[('fb','fb',.001,seed,2.)for seed in range(4301,4313)]
def one(task):
 side,ic,dt,seed,settle=task
 return simulate(side,ic,dt=dt,random=seed,settle=settle,restart=True)
if __name__=='__main__':
 with Pool(3) as pool:out=pool.map(one,cases,chunksize=1)
 print([s['ok']for s in out]);save(D/'stress.json',out)
