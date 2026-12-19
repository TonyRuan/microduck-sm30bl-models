from sprint import *
def task(job):
 i,lag,ratio=job
 z=v.run(('balance',str(D/f'run{i}'),ratio,lag,.75,0,0,2),False,20)
 v.save(D/f'ver{i}_{lag}_{ratio}.json',z)
 print(i,lag,ratio,z['stop'],*[round(z[t],4) for t in 'sec dx dy sat rms yaw lift slip'.split()],flush=True)
 return z
if __name__=='__main__':
 with mp.Pool(4) as pool:
  items=[int(i) for i in sys.argv[1:]]
  jobs=[(i,0,1.)for i in items]
  if len(items)==1:jobs.extend((items[0],l,r)for l,r in [(5,1.),(10,1.),(0,.85),(5,.9)])
  pool.map(task,jobs,chunksize=1)
