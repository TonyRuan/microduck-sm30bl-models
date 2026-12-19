"""Manufacturing allowance near existing edges; the cut remains a 3D isosurface."""
from extract import *
from show import path
def edge(k,R):
 b,o,t,r=plan(k);field,org,h=shoal(k)
 v=np.argwhere(field<.96);xyz=org+v*h
 for a,lo in enumerate([25.,42.5,220.]):
    T=np.eye(3,4)[[[1,2,0],[0,2,1],[0,1,2]][a]]
    section=b.trim_by_plane(np.eye(3)[a],lo)
    # Distance to existing free edges, split seam, including the old hip/tool openings
    outline=path(section.transform(T)).buffer(.02).buffer(-.02)
    active=xyz[:,a]>lo-.5
    p=xyz[active]@T[:,:3].T
    keep=~sh.contains_xy(outline.buffer(-R),*p[:,:2].T)
    field[tuple(v[active][keep].T)]=1.
 field=nd.gaussian_filter(field,.55)
 for w in (.44,.56,.66):
    tag='edge%d_%d'%(round(R*10),round(w*100))
    candidate(k,w,1.1,t,b,(field,org,h),D/'trials'/tag)
if __name__=='__main__':
 for k in N[:2]:
    for R in (1.9,2.6):edge(k,R)
