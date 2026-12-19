"""Local offline SIMP history player. Density bytes are rounded only for display."""
from pathlib import Path
import os,json,numpy as np,base64,io
from PIL import Image
H=Path(__file__).resolve().parent;P=H.parent
variant=os.environ.get('VARIANT','E')
F=(variant=='F')
art=H/'strong' if F else H
root=art if F else P
def b64(v):return base64.b64encode(v).decode('ascii')
def chart(label,im,fixed,rho):
 # Flatten visible material indices. -1 background; -2 non-design.
 a=np.asarray(im,int);ok=a>=0;b=a[ok];c=a.copy()
 c[ok]=np.where(fixed[b],-2,b)
 mask=c>=0
 return dict(title=label,h=len(c),w=c.shape[1],mask=b64(np.uint8(mask.astype(int)+(c==-2).astype(int)*2).tobytes()),n=int(mask.sum()),d=b64(np.uint8(np.rint(250*np.clip(rho[:,c[mask]],0,1))).tobytes()))
def projection(v,az,direction):
 axes=[j for j in range(3) if j!=az]
 # x horizontal, z or y vertical
 a=np.rint(v[:,axes]-v[:,axes].min(0)).astype(int)
 idx=np.argsort(v[:,az]*direction,kind='stable');c=np.full(a.max(0)[::-1]+1,-1)
 c[a[idx,1],a[idx,0]]=idx
 return c[::-1]
def photo(n):
 f=Image.open(art/f'D{n}.png')
 m=io.BytesIO();f.save(m,'JPEG',quality=94,subsampling=0)
 return 'data:image/jpeg;base64,'+b64(m.getvalue())
def load(k):
 charts=[]
 if k.startswith('head_'):
  s=k[-1];a=np.load(H/f'head/v{59 if F else 38}/field{s}.npz');v=a['xyz'].copy();v[:,1]=abs(v[:,1])
  fix=a['fixed'];rho=a['rho'];nd=sum(~fix)
  for axis,d,label in [(1,1,'外侧'),(2,1,'顶部'),(2,-1,'底部')]:
   charts.append(chart(label,projection(v,axis,d),fix,rho))
  note='六个独立推压工况。灰色保留上喙、接地带、接合边及安装区等。两侧视图均将鸭喙朝右。'
  n=5 if s=='L' else 6
 elif k.startswith('body_'):
  s=k[-1];a=np.load(H/f'body/{s}_0.32.npz');ix=a['cell_to_column'];v=a['cell_xyz'];fix=ix<0;nd=a['density'].shape[1]
  rho=a['density'][:,ix.clip(0)]
  for axis,label in [(1,'外侧'),(2,'顶部'),(0,'前侧')]:charts.append(chart(label,projection(v,axis,1),fix,rho))
  note='允许区沿壁厚共享变量。固定电池耳、髋座和下缘。右侧镜像显示，右图为两片躯壳。';n=2
 elif k=='face':
  a=np.load(H/'face/web/density.npz');inside=a['inside'];idx=np.arange(len(inside));idx[~inside]=-1
  shape=a['frames'].shape
  rho=a['frames'].reshape(shape[0],-1);fix=~np.isin(np.arange(len(inside)),np.flatnonzero(inside)[a['active']]);nd=len(a['active'])
  charts=[chart('正面',idx.reshape(shape[1:])[::-1],fix,rho)]
  note='四个螺孔处约束，面内七个载荷。中央圆环、螺钉座及原有孔位周围保留。';n=4
 else:
  a=np.load(H/'bill/robust.npz');rho=a['rho'];ij=a['ij'];nd=len(ij);z=ij-ij.min(0);img=np.full(z.max(0)+1,-2);img[z[:,0],z[:,1]]=np.arange(nd)
  charts=[chart('底板设计区',img[::-1],np.zeros(nd,bool),rho)]
  note='显示下喙底板局部，前缘朝上。两档三维网格共用贯穿变量，横筋、铰接耳与夹持沿保留。';n=3
 change=json.loads((root/f'P6{variant}_FDM/checks/change.json').read_text())[k]
 old=json.loads((P/'P6D_FDM/checks/change.json').read_text())[k]
 return dict(views=charts,unit=k,nd=int(nd),steps=len(rho),note=note,image=photo(n),windows=change['windows'],old=round(old['mass_g'],2),mass=round(change['mass_g'],2))
if __name__=='__main__':
 parts=[dict(name=name,**load(k))for k,name in zip(['face','head_L','head_R','body_L','body_R','lower_bill'],['前面板','左头壳','右头壳','左躯壳','右躯壳','活动下喙'])]
 text=(H/'player.html').read_text().replace('/*DATA*/[]',json.dumps(parts,ensure_ascii=False,separators=(',',':')))
 (root/f'P6{variant}_Skins/density.html').write_text(text.replace('P6E','P6'+variant))
