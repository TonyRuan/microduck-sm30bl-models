from show import *
def audit(k,which=''):
    sign=1 if k.endswith('L')else -1
    p=D/'trials'/which if which else D
    after=solid(tm.load(p/'cad'/(k+'.stl')).apply_transform(layout(k)[1]))
    before=solid(orig(k))
    old=solid(orig(k,G))
    mid=[solid(tm.load(G/f'{n}.stl').apply_transform(layout(k)[1])) for n in ['rear_tray','trunk']]
    results=[]
    for a,lo in enumerate([25.,42.5,220.]):
        T=np.eye(3,4)[[[1,2,0],[0,2,1],[0,1,2]][a]]
        U=np.eye(3)[a]
        pack=np.array([[-85.5,0.,130.5],[-45.5,21.5,209.5]])
        walls=[path(t.trim_by_plane(U,lo).transform(T)).buffer(0)for t in [before,old,after]]
        ij=[q for q in range(3)if q!=a]
        cap=sh.box(*pack[:,ij].ravel())
        obstruct=sh.unary_union([path(t.trim_by_plane(U,pack[1,a]).transform(T))for t in mid])
        added=walls[0]-walls[2]
        leak=added.intersection(cap-obstruct)
        prior=(walls[0]-walls[1]).intersection(cap-obstruct)
        results.append(dict(axis='xyz'[a],cut_projection_mm2=added.area,new_leak_mm2=leak.area,old_leak_mm2=prior.area))
    return results
if __name__=='__main__':
    q={k:audit(k)for k in N[:2]}
    print(q);save(D/'visibility.json',q)
