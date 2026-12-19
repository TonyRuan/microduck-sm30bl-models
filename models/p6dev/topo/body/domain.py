from functools import lru_cache
from fem import *
import shapely as shp
from scipy.ndimage import distance_transform_edt
# Only 3 broad pull directions. Each pixel through a wall can become a new through-opening.
lo=[25.,42.5,220.]
@lru_cache(None)
def blocker(side,a):
    m=tm.util.concatenate([tm.load(P/f'P6C/P6/simulation/assets/{k}.stl') for k in ('rear_tray','trunk')])
    if side=='R':m.apply_scale([1,-1,1])
    pack=np.array([[-85.5,0.,130.5],[-45.5,21.5,209.5]])
    ij=[q for q in range(3) if q!=a]
    area=shp.box(*pack[:,ij].ravel())
    tri=m.triangles
    ok=(tri[:,:,a].min(1)>pack[1,a])&(tri[:,:,a].max(1)<lo[a])
    r=shp.polygons(tri[ok][:,:,ij])
    poly=shp.union_all(r[(shp.area(r)>1e-8)&shp.intersects(r,area)])
    return area.difference(poly)
def classify(pts,side):
    x,y,z=pts.T
    eligible=[(x>lo[0])&(z>171)&(z<196.5)&(y>2.)&(y<35.), (y>lo[1])&(z>174)&(z<231)&(x<18)&(x>-66),
              (z>lo[2])&(y>2.)&(y<43.5)&(x<-4)&(x>-69)]
    # Exclude the mount pads and generous service clearance for the battery tray and hip.
    keep=(np.hypot(x+57.33,z-211.55)<11.6)|(np.hypot(x+36.53,z-176.1)<10.2)
    keep|=(x>15)&(y>25)&(z>195)|(x>26)&(y>20)&(z>194)
    return [e&~keep for e in eligible]
def domains(p,side):
    xyz=p['cells'];dx=p['dx']
    masks=classify(xyz,side);types=np.zeros(len(xyz),int)-1
    for a,mask in enumerate(masks):types[mask]=a
    maps=[]
    for a,mask in enumerate(masks):
        ij=[q for q in range(3)if q!=a];shape=np.array(p['dims'])[ij]
        e=p['inds'][:,ij]
        def counts(selection):
            return np.bincount(np.ravel_multi_index(e[selection].T,shape),minlength=np.prod(shape)).reshape(shape)
        full=counts(xyz[:,a]>lo[a]);region=counts(types==a)
        thickness=(full>0)&(full*dx<=4.7)&(full==region)
        u,v=np.indices(shape)*dx+(p['origin'][ij]+dx/2)[:,None,None]
        clear=~shp.contains_xy(blocker(side,a).buffer(.85),u,v)
        ok=(distance_transform_edt(thickness)*dx>=2.1)&clear
        maps.append((a,e,ok,u,v,region))
    return maps,types
if __name__=='__main__':
 for side in 'LR':
    p=prepare(original(side),1.,side)
    maps,types=domains(p,side)
    for a,e,ok,u,v,region in maps:
        print(side,a,len(p['cells']),region.sum(),ok.sum(),region[ok].sum())
        if side=='L':
            a1=np.where(ok,'#',np.where(region>0,'.',' '))
            print('\n'.join(''.join(r) for r in a1[::2,::-3].T if any(r!=' ')))
