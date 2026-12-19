from tune import *
import json
def profile(t,start=460,full=634,end=726,zero=910):
    rise=np.clip(np.minimum((t-start)/(full-start),(zero-t)/(zero-end)),0.,1.)
    return rise*rise*(3-2*rise)
def adjust(x,idx,delta=6.65):
    y=x.copy();y[...,7]+=np.radians(delta)*profile(idx)
    return y
def thin(q):
    out=g.audit(q,ground=False)
    return {k:[min(v),max(v),len(v)]for k,v in out['hits'].items()}
if __name__=='__main__':
 for i in [75,0,10]:
    x=source(i)
    for d in [6.65,0]:
        y=adjust(x,np.arange(len(x)),d)
        z=gaps(y[450:920]);h=thin(y if d else y[450:920])
        print(i,d,round(float(z.min()),4),z.argmin()+450,h,flush=True)
