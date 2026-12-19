from mixed import *
k='head_L';m=[original(k),tr.load(parts()[k])]
sol=[md.Manifold(md.Mesh64(np.array(a.vertices,order='C'),np.array(a.faces,dtype='uint64',order='C')))for a in m]
def span(x,y,a):
 q=a.ray_cast((x,y,440.),(x,y,385.))
 return [round(q[2*i].position[2]-q[2*i+1].position[2],4)for i in range(len(q)//2)]
data=[]
for y in np.arange(4.5,53,2):
 row=[89.52,y]+[span(89.52,y,a)for a in sol];data.append(row);print(row)
save(D/'upper/vertical_sections.json',data)
