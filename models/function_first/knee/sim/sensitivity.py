"""Fixed walking under derating and the opposite-direction motor budget."""
import multiprocessing as mp,json
from elastic import D,run
if __name__=='__main__':
    tests=[(name+'_'+str(int(100*ratio)),k,.023,ratio) for ratio in [.95,.90,.85] for name,k in [('stock',None),('hardware',0.),('assist',380.)]]
    with mp.get_context('fork').Pool(4) as pool:rows=pool.map(run,tests,chunksize=1)
    (D/'derated.json').write_text(json.dumps(rows,indent=2)+'\n')
