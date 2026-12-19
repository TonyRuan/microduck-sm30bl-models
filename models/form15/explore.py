from balance import *
import itertools
def scanpose(label):
    s=pose_duck(label)
    obs=[]
    for j,t in enumerate(itertools.product([-2,-5,-10,-15,-20,-25,-30],[-20,-10,0,10,20],[-30,-20,-10,0,10],[-45,-30,-20,-10,0])):
        n,h,i,k=t
        v=evaluate(s,n,h,(i,k,4))
        if v['torque'] is not None:
            v.pop('raw');obs.append(v)
    save(D/'data'/(label+'_grid.json'),obs)
    for n in sorted(set(v['n']for v in obs)):
        ok=[v for v in obs if v['n']==n and v['shell']>2 and v['lower']>2 and min(v['contacts'].get('foot',0),v['contacts'].get('guard',0))>2]
        if ok:
            a=min(ok,key=lambda q:q['torque']);print(n,len(ok),a['h'],a['leg'],round(a['torque'],3),a['axis'],{k:round(v,1) for k,v in a['contacts'].items()},flush=True)
if __name__=='__main__':scanpose(sys.argv[1])
