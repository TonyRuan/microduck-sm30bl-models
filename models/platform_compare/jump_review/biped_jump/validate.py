"""Recheck selected controls with exact original geometry, both servo envelopes, and true flight metric."""
from inspect_trace import *
from biped import audit
def pair(case):
    seq=np.load(D/(case+'.npz'))['ctrl']
    out=[];prior=None
    for t in (False,True):
        r,X=evaluate(seq,case,taper=t)
        if prior is not None and np.array_equal(X['q'],prior):
            r['cad']=out[-1]['cad']
        else:
            idx=np.arange(len(X['q']))
            k,n,hits=audit.audit((case,X['q'][:,7:],idx))
            r['cad']=dict(samples=n,intersections=len(hits),first=hits[:4])
        if 'cad' not in r:r['cad']=out[-1]['cad']
        prior=X['q']
        flight=max(r['all_flights'],key=lambda c:c['duration_ms'],default={})
        r['event_longest']=flight
        out.append(r)
        print(case,t,r['cad'],flight,flush=True)
    (D/(case+'_checked.json')).write_text(json.dumps(out,indent=2)+'\n')
if __name__=='__main__':
    audit.initguard()
    for k in sys.argv[1:]:pair(k)
