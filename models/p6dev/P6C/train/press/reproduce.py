"""Rebuild selected P6C pressing targets from both CMA-ES checkpoint arrays."""
import sys
from pathlib import Path
import numpy as np
here=Path(__file__).resolve().parent
root=next(p for p in here.parents if (p/'brace.npz').exists())
def adjustment(filename, row, knots, scale):
    with np.load(here/filename) as f:
        coeff=np.vstack([f['x'],f['mean']])[row].reshape(-1,5)
    basis=np.stack([np.interp(np.arange(140),knots,v)for v in np.eye(len(knots))[1:-1]],1)
    return (basis@coeff)*(np.pi/180.)*np.array(scale)
def rebuild():
    first=adjustment('search.npz',155,[28,34,39,44,49,53,57,61,65],[4,4,4,4,4])
    second=adjustment('second.npz',331,[27,31,35,38,42,46,50,54,57,61],[3,2,3,3,3])
    returns=first+second
    with np.load(here/'reference.npz') as f:
        reference=f['reference']
    return dict(adjustment=returns,reference=reference,gains=np.array([.08,.02,.16,.010,.45]))
if __name__=='__main__':
    new=rebuild()
    if '--write' in sys.argv:
        np.savez(root/'brace.npz',**new)
    with np.load(root/'brace.npz')as src:
        for k,v in new.items():
            diff=np.abs(src[k]-v).max()
            print(k,diff)
            assert diff<1e-11
