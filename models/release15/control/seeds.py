from jitseed import *
if __name__=='__main__':
 jobs=[('balance',p+'_'+str(i),1,-10,.75,0,0)for p in sys.argv[1:] for i in range(8776,8782)]
 with mp.Pool(6)as pool:data=pool.map(run,jobs,chunksize=1)
 save(O/'seeds.json',data)
