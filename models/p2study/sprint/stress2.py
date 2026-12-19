from check import *
if __name__=='__main__':
 with mp.Pool(4) as pool:
  items=[int(i) for i in sys.argv[1:]]
  jobs=[(i,l,r)for i in items for l,r in [(5,1.),(10,1.),(0,.85),(5,.9)]]
  z=pool.map(task,jobs,chunksize=1)
 v.save(D/'stress2.json',z)
