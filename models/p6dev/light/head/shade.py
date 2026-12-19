from inspectgeo import *
def thickness(m,axis,mask):
 m=m.copy();axis=np.array(axis)
 verts=(m.vertices[:,axis]*[1,1,1])
 sel=mask(verts[m.faces].mean(axis=1))
 tri=verts[m.faces[sel]]
 S=4
 xy0=np.floor(np.min(tri[:,:,:2],axis=(0,1))/10)*10-10
 xy1=np.ceil(np.max(tri[:,:,:2],axis=(0,1))/10)*10+10
 grid=np.zeros(((xy1-xy0)*S).astype(int))
 N=m.face_normals[sel,axis[2]]
 for points,n in zip(tri,N):
  if abs(n)<1e-8:continue
  pts=(points[:,:2]-xy0)*S-.5
  sub=np.s_[int(np.ceil(pts[:,0].min())):int(np.floor(pts[:,0].max()))+1,int(np.ceil(pts[:,1].min())):int(np.floor(pts[:,1].max()))+1]
  i=np.mgrid[sub]
  if i.size==0:continue
  i1,i2=np.linalg.solve((pts[1:]-pts[0]).T,i.reshape(2,-1)-pts[0,:,None])
  z=points[0,2]+(points[1,2]-points[0,2])*i1+(points[2,2]-points[0,2])*i2
  grid[sub]+=(np.sign(n)*z*((i1>=0)&(i2>=0)&(i1+i2<1))).reshape(i.shape[1:])
 cs=np.array([[240,240,245],[193,219,236],[89,156,213],[32,117,172],[38,109,113],[27,73,95],[243,140,66],[211,50,65],[142,47,63]],dtype=np.uint8)
 c=cs[np.rint(grid.T[::-1]*2).clip(0,len(cs)-1).astype(int)]
 M=Image.fromarray(c);d=ImageDraw.Draw(M)
 for x in np.arange(xy0[0]+10,xy1[0],10):
  u=int((x-xy0[0])*S)
  d.text((u-5,5),str(int(x)),fill='black')
  for y in np.arange(xy0[1]+10,xy1[1],10):
   w=int((xy1[1]-y)*S)
   d.ellipse((u-1,w-1,u+1,w+1),fill='black')
   d.text((2,w-7),str(int(y)),fill='black')
 return M
def report(s,m):
 m=m.copy()
 if s=='R':m.apply_scale([1,-1,1])
 side=thickness(m,[0,2,1],lambda p:p[:,2]>0)
 roof=thickness(m,[0,1,2],lambda p:p[:,2]>392)
 bot=thickness(m,[0,1,2],lambda p:p[:,2]<353)
 W=max(i.width for i in [roof,side,bot])
 M=Image.new('RGB',(W,sum(i.height for i in [side,roof,bot])),'white');h=0
 for i in [roof,side,bot]:M.paste(i,(0,h));h+=i.height
 return M
if __name__=='__main__':
 out=Image.new('RGB',(1860,1400),'white')
 for j,s in enumerate('LR'):
  model=t.load(f'../../P6C/P6/simulation/assets/head_{s}.stl')
  out.paste(report(s,model),(930*j,0))
 out.save('thick.png')
