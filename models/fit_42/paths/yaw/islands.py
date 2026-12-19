"""Check for print islands after the lip trim, at full resolution and both FEA resolutions."""
from neck import *
from fea import PORTS
def scan(name,dx):
 path=D/(name+'.stl')
 raw=trimesh.load_mesh(path)
 origin=np.array(PORTS[name]['ports'][0]['center'])+dx*np.array([.231,.426,.327])
 lo=np.floor((raw.bounds[0]-origin)/dx).astype(int)-1
 hi=np.ceil((raw.bounds[1]-origin)/dx).astype(int)+1
 edges=[origin[i]+np.arange(lo[i],hi[i]+1)*dx for i in range(3)]
 mask=inside_grid(raw,edges);groups,count=label(mask);v=np.bincount(groups.ravel())[1:]
 largest=[]
 for j in np.argsort(v)[-4:-1]:
    xyz=(np.argwhere(groups==j+1)+lo+.5)*dx+origin
    largest.append(dict(volume_mm3=v[j]*dx**3,lo=xyz.min(0).round(1).tolist(),hi=xyz.max(0).round(1).tolist()))
 ans=dict(name=name,sha256=hashfile(path),dx=dx,secondary_volume_mm3=(v.sum()-v.max())*dx**3,largest_islands=largest)
 print(name,dx,ans['secondary_volume_mm3'],largest[-1] if largest else None,flush=True)
 return ans
if __name__=='__main__':
 out('islands.json',[scan(side+'_yaw_roll',dx) for side in ['left','right'] for dx in (1.40,1.05,.35)])
