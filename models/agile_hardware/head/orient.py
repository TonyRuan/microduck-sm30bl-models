from common import *
def metrics(mesh,dirs):
    dots=mesh.face_normals@dirs.T
    mn=(mesh.vertices@dirs.T).min(0)
    ht=(mesh.triangles_center@dirs.T-mn[None,:])
    area=np.where(dots<-np.sin(np.radians(50)),-dots,0)*mesh.area_faces[:,None]
    cm=mesh.center_mass@dirs.T-mn
    cost=(area*ht).sum(0)
    return cost,area.sum(0),np.sum((ht<1)*area,0),cm
if __name__=='__main__':
 for key in ['head_R','head_L','lower_bill']:
    m=original(key)
    print(key)
    dirs=np.vstack([np.eye(3),-np.eye(3),tr.creation.icosphere(subdivisions=3).vertices])
    out=np.column_stack([dirs,*metrics(m,dirs)])
    print(np.round(out[:6],2))
    print(np.round(out[out[:,3].argsort()[:9]],2))
