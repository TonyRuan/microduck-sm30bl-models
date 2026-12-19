from cuts import *
def protection(side,style):
    m=tm.util.concatenate([tm.load(P/f'P6C/P6/simulation/assets/{k}.stl') for k in ('rear_tray','trunk')])
    if side=='R':m.apply_scale([1,-1,1])
    from shapely.geometry import MultiPoint
    result=[]
    for index,(w,i) in enumerate(zip(windows(style),[2,2,0,1,1])):
        j,k=[q for q in range(3) if q!=i]
        shape=MultiPoint(w.vertices[:,[j,k]]).convex_hull
        a,b,c,d=shape.bounds
        A,B=np.meshgrid(np.arange(a,c,.4),np.arange(b,d,.4))
        good=contains_xy(shape,A,B)
        p=np.tile(w.vertices.max(0),(good.sum(),1));p[:,j]=A[good];p[:,k]=B[good]
        pack=np.array([[-85.5,0.,130.5],[-45.5,21.5,209.5]])
        p=p[(p[:,j]>=pack[0,j])&(p[:,j]<=pack[1,j])&(p[:,k]>=pack[0,k])&(p[:,k]<=pack[1,k])]
        if not len(p):
            result.append(dict(i=index,n=0,clear=0));continue
        hits,ix,fi=m.ray.intersects_location(p, -np.tile(np.eye(3)[i],(len(p),1)))
        free=np.ones(len(p),dtype=bool);free[ix[hits[:,i]>pack[1,i]]]=False
        q=p[free]
        result.append(dict(i=index,n=len(p),clear=int(free.sum())))
        if len(q):
            print(index,i,len(p),len(q), q.min(0),q.max(0), q[::max(1,len(q)//6)].round(1))
    return result
if __name__=='__main__':
    for side in ['L','R']:print(side,protection(side,sys.argv[1]))
