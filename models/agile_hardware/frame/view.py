from core import *
from numba import njit
from PIL import Image,ImageFont,ImageDraw
from scipy.ndimage import gaussian_filter
@njit
def render(tris,shade,d,image):
    for ii in range(len(tris)):
        tri=tris[ii]
        a,b,c=tri
        x0=max(0,int(min(a[0],b[0],c[0])));x1=min(d.shape[1],int(max(a[0],b[0],c[0]))+1)
        y0=max(0,int(min(a[1],b[1],c[1])));y1=min(d.shape[0],int(max(a[1],b[1],c[1]))+1)
        det=(b[0]-a[0])*(c[1]-a[1])-(b[1]-a[1])*(c[0]-a[0])
        if abs(det)<1e-6:continue
        for y in range(y0,y1):
            for x in range(x0,x1):
                u=((x-a[0])*(c[1]-a[1])-(y-a[1])*(c[0]-a[0]))/det
                if not 0<=u<=1:continue
                v=((y-a[1])*(b[0]-a[0])-(x-a[0])*(b[1]-a[1]))/det
                if v<0 or v+u>1:continue
                z=a[2]+u*(b[2]-a[2])+v*(c[2]-a[2])
                if z>d[y,x]:d[y,x]=z;image[y,x]=shade[ii]
def unit(a):return np.asarray(a)/np.linalg.norm(a)
def pair(k,eye):
    old=stock(k);new=tm.load_mesh(D/'cad'/f'{k}.stl')
    ez=unit(eye);ex=unit(np.cross([0,0,1],ez));ey=np.cross(ex,ez)
    R=np.stack([ex,ey,ez]).T
    shape=np.array([1090,740])
    pts=old.vertices@R
    scale=min((shape-70)/np.ptp(pts[:,:2],axis=0));center=(pts.max(0)+pts.min(0))/2
    def img(m):
        v=(m.vertices@R-center)*scale+np.r_[shape/2,0]
        z=np.ones(shape[::-1],dtype=float)*-1e6
        g=np.zeros_like(z)
        n=m.face_normals@R
        shade=.52+.35*np.clip(n@unit([-.64,-1,.62]),0,1)+.21*np.clip(n[:,2],0,1)+.09*np.clip(n@unit([1,0,0]),0,1)
        render(np.array(v[m.faces]),np.array(shade),z,g)
        ao=np.zeros_like(z)
        for r in (4,16,45):
            for u in [(0,1),(1,0),(0,-1),(-1,0),(1,1),(-1,-1),(1,-1),(-1,1)]:
                dz=np.roll(z,np.asarray(u)*r,(0,1))-z
                ao+=np.clip(dz/(2*r),0,1)/24
        return z,g*(1-.7*gaussian_filter(ao,3))
    dz,gg=img(old);nz,ng=img(new)
    def color(z,g,pre):
        out=np.full((*z.shape,3),255,dtype=float)
        out[z>-1e5]=np.where(((dz-nz)>.2)[:,:,None] & pre,np.array([245,150,52]),np.array([63,145,178]))[z>-1e5]*g[z>-1e5,None]
        return Image.fromarray(out.clip(0,255).astype(np.uint8)).resize((545,370),Image.Resampling.LANCZOS)
    return color(dz,gg,True),color(nz,ng,False)
if __name__=='__main__':
    img=Image.new('RGB',(1420,1400),'white')
    draw=ImageDraw.Draw(img)
    def label(x,y,txt,sz,c='#172f41',bold=False):
        f=ImageFont.truetype('/System/Library/Fonts/STHeiti '+('Medium' if bold else 'Light')+'.ttc',sz)
        draw.text((x,y),txt,font=f,fill=c)
    label(54,42,'头部内架减重',42,bold=True)
    label(56,107,'原结构与候选件在每行保持同一视角和比例。重量按 5 道墙、35% 网格填充复切，不计支撑。',23)
    label(461,175,'原件 · 橙色部分移除',27,'#b36213',True);label(1024,175,'候选件 · 保留孔座',27,'#18566f',True)
    for i,(k,eye,nm) in enumerate(zip(keys[1:],[[.55,-1,1.5],[-.52,-1,.42],[1.5,-1,1.1]],['头部承架','偏航侧倾桥','俯仰偏航桥'])):
        yy=224+i*385
        draw.line((55,yy,1360,yy),'#dfe7ed',2)
        a,b=pair(k,eye)
        img.paste(a,(269,yy+10));img.paste(b,(831,yy+10))
        old=read(ROOT/'weight_review/slice/stats'/f'grid35_{k}.json')['mass']
        new=read(D/'checks'/f'{k}.json')['mass']
        label(55,yy+120,nm,28,bold=True)
        label(55,yy+170,f'{old:.2f} → {new:.2f} g',24)
        label(55,yy+211,f'减重 {(1-new/old)*100:.1f}%',24,'#18566f')
    img.save(D/'comparison.png')
