"""Draw measured orthographic inspection sheets from the six released print STLs."""
import csv
from functools import lru_cache
from io import BytesIO
from pathlib import Path
import sys

import numpy as np
import trimesh
from numba import njit
from PIL import Image
from scipy.ndimage import binary_erosion, maximum_filter

# Use the installed PDF runtime when ReportLab is not in the CAD interpreter.
try:
    import reportlab
except ImportError:
    bundled = Path.home()/'.cache/codex-runtimes/codex-primary-runtime/dependencies/python/lib/python3.12/site-packages'
    sys.path.append(str(bundled))
from reportlab.pdfgen import canvas
from reportlab.lib.colors import HexColor
from reportlab.lib.pagesizes import A4, landscape
from reportlab.lib.utils import ImageReader
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.ttfonts import TTFont

HERE = Path(__file__).resolve().parent
PARTS = HERE.parent/'left_foot_print'
PAGE = landscape(A4)
INK='#1C3539'; MID='#52676A'; TEAL='#007668'; HAIR='#C4D1CD'; BRIGHT='#EEF5F2'
VIEWS = {
    'xy': ([1,0,0],[0,1,0]),
    'xz': ([1,0,0],[0,0,1]),
    'yz': ([0,1,0],[0,0,1]),
    'iso': ([1,1,0],[-.55,.55,1.15])
}
NOTES = {
    '01': [('连接活动叉','4 颗 M3×8 低圆头螺钉自足底装入。','矩形孔中心距 10 × 12 mm。'),
           ('承压面','螺头安装面至活动叉贴合面为 3.5 mm。','清理沉孔，装后检查螺头低于足底。'),
           ('打印摆向','足底贴床，朝上开口接踝部机构。','左右按鸭子自身朝向区分。')],
    '02': [('脚掌接口','4 个 Ø3.4 通孔，孔中心距 10 × 12 mm。','叉内侧的六角槽预装 4 枚 M3 螺母。'),
           ('驱动臂接口','两孔中心距 10 mm，导孔 Ø4.0。','装 2 枚 RX-M3×5.7 热熔螺母。'),
           ('从动端','圆隔套长 8 mm，外径 Ø5。','M3×14 低圆头配小平垫和普通螺母。')],
    '03': [('舵盘外围','4 个 Ø3.4 通孔，节圆 Ø16.5。','M3×6 沉头螺钉锁入金属舵盘。'),
           ('叉架连接','尾部两孔中心距 10 mm。','用 2 颗 M3×8 沉头螺钉接活动叉。'),
           ('中心孔','中央 Ø7.1 通孔留出中心螺钉空间。','舵盘接合面贴床，沉头孔朝上。')],
    '04': [('舵机耳位','4 个 Ø3.4 通孔，孔中心距 9.8 × 48.4 mm。','用 4 颗 M3×12 沉头螺钉固定舵机耳。'),
           ('小腿接口','左脚踝采用固定座本地 +X 一侧。','4 个 Ø3.4 通孔排成 12 × 12 mm 方阵。'),
           ('轴承座','座孔设计 Ø10.15，安装 MR105ZZ。','轴承外径 Ø10、内径 Ø5、宽 4 mm。')],
    '05': [('两端沉头孔','两孔中心距 18.7 mm，通孔 Ø2.24。','装 2 颗 M2×8 沉头螺钉和 M2 螺母。'),
           ('中心开口','中孔 Ø8.3，为轴套与内圈留出空间。','压盖定位轴承的外圈。'),
           ('打印摆向','薄面贴床，两个螺钉沉头朝上。','打印后检查圆周和沉头边缘。')],
    '06': [('脚踝端','安装端与 04 固定座本地 +X 侧相接。','4 孔中心距 12 × 12 mm。'),
           ('膝关节端','另一端连接膝部活动叉。','4 孔中心距 10 × 12 mm。'),
           ('首件试装','在脚踝端，从连杆外侧装 4 颗 M3×8。','低圆头配固定座内侧的 M3 防转螺母。')]
}


@njit
def project_mesh(triangles, normals, width, height):
    depth = np.full((height,width),-1.e30,dtype=np.float32)
    normal_map=np.zeros((height,width,3),dtype=np.float32)
    for i,tri in enumerate(triangles):
        n=normals[i]
        if n[2]<=1.e-7:
            continue
        x0,y0,z0=tri[0];x1,y1,z1=tri[1];x2,y2,z2=tri[2]
        den=(y1-y2)*(x0-x2)+(x2-x1)*(y0-y2)
        if abs(den)<1.e-10:
            continue
        lo_x=max(int(np.floor(min(x0,x1,x2))),0);hi_x=min(int(np.ceil(max(x0,x1,x2))),width-1)
        lo_y=max(int(np.floor(min(y0,y1,y2))),0);hi_y=min(int(np.ceil(max(y0,y1,y2))),height-1)
        for row in range(lo_y,hi_y+1):
            y=row+.5
            for col in range(lo_x,hi_x+1):
                x=col+.5
                a=((y1-y2)*(x-x2)+(x2-x1)*(y-y2))/den
                b=((y2-y0)*(x-x2)+(x0-x2)*(y-y2))/den
                c=1-a-b
                if min(a,b,c)<-1.e-7:
                    continue
                z=a*z0+b*z1+c*z2
                if z>depth[row,col]:
                    depth[row,col]=z
                    normal_map[row,col]=n
    return depth,normal_map


def view_image(mesh, key, visual_scale):
    u,v=map(lambda a:np.array(a,dtype=float),VIEWS[key])
    u/=np.linalg.norm(u);v/=np.linalg.norm(v)
    basis=np.column_stack([u,v,np.cross(u,v)])
    q=mesh.vertices@basis;n=mesh.face_normals@basis
    low=q[:,:2].min(axis=0);length=q[:,:2].max(axis=0)-low
    px=visual_scale*4.
    # Add a narrow margin so silhouette pixels remain within the image.
    q[:,:2]=(q[:,:2]-low)*px+3.
    wh=np.ceil(length*px+6).astype(int)
    dep,norm=project_mesh(q[mesh.faces],n,*wh)
    mask=dep>-1.e29
    outline=mask & ~binary_erosion(mask,iterations=2)
    crease=np.zeros_like(mask)
    for ax in [0,1]:
        a=(slice(1,None),slice(None)) if ax==0 else (slice(None),slice(1,None))
        b=(slice(None,-1),slice(None)) if ax==0 else (slice(None),slice(None,-1))
        ok=mask[a]&mask[b]
        sharp=(np.einsum('ijk,ijk->ij',norm[a],norm[b])<.88)
        discontinuous=(abs(dep[a]-dep[b])>max(.42,3.25/px))
        crease[a]|=ok&(sharp|discontinuous)
    line=outline | (mask & maximum_filter(crease,size=2))
    shade=np.clip(.55*norm[:,:,2]-.45*norm[:,:,0]+.23*norm[:,:,1],-1.,1.)
    base=np.where(mask,217+17*shade,255)
    color=np.stack([base-5*mask,base+1*mask,base-1*mask],axis=2)
    color[line]=[42,69,70]
    image=Image.fromarray(np.clip(color[::-1],0,255).astype('uint8'))
    return ImageReader(image),length,3/px


def label(doc,x,y,t,size=10,bold=False,color=INK,align='left'):
    doc.setFont('SCB' if bold else 'SC',size)
    doc.setFillColor(HexColor(color))
    getattr(doc, {'left':'drawString','right':'drawRightString','center':'drawCentredString'}[align])(x,y,t)


def line(doc,x1,y1,x2,y2,color=HAIR,width=.55):
    doc.setStrokeColor(HexColor(color));doc.setLineWidth(width);doc.line(x1,y1,x2,y2)


def arrow_tip(doc,x,y,direction):
    v=np.array(direction,dtype=float);v/=np.linalg.norm(v)
    w=np.array([-v[1],v[0]])
    tip=np.array([x,y]);base=tip+v*4
    doc.setFillColor(HexColor(TEAL));path=doc.beginPath();path.moveTo(*tip)
    path.lineTo(*(base+1.55*w));path.lineTo(*(base-1.55*w));path.close()
    doc.drawPath(path,stroke=0,fill=1)


def horizontal_dimension(doc,x0,x1,edge_y,text):
    y=edge_y-12
    for x in (x0,x1):line(doc,x,edge_y-2,x,y-3,TEAL,.4)
    line(doc,x0,y,x1,y,TEAL,.55)
    arrow_tip(doc,x0,y,[1,0]);arrow_tip(doc,x1,y,[-1,0])
    label(doc,(x0+x1)/2,y-12,text,9.5,True,TEAL,'center')


def vertical_dimension(doc,y0,y1,edge_x,text):
    x=edge_x+13
    for y in (y0,y1):line(doc,edge_x+2,y,x+3,y,TEAL,.4)
    line(doc,x,y0,x,y1,TEAL,.55)
    if y1-y0>16:
        arrow_tip(doc,x,y0,[0,1]);arrow_tip(doc,x,y1,[0,-1])
    else:
        line(doc,x,y0-6,x,y1+6,TEAL,.5)
        arrow_tip(doc,x,y0,[0,-1]);arrow_tip(doc,x,y1,[0,1])
    label(doc,x+5,(y0+y1)/2-3,text,9.5,True,TEAL)


def panel(doc,mesh,key,center,scale,dims=()):
    im,ext,margin=view_image(mesh,key,scale)
    w,h=ext*scale;cx,cy=center
    x=cx-w/2;y=cy-h/2;pad=margin*scale
    doc.drawImage(im,x-pad,y-pad,width=w+2*pad,height=h+2*pad)
    if 'x' in dims:horizontal_dimension(doc,x,x+w,y,f'X  {mesh.extents[0]:.2f}')
    if 'y' in dims:vertical_dimension(doc,y,y+h,x+w,f'Y  {mesh.extents[1]:.2f}')
    if 'z' in dims:vertical_dimension(doc,y,y+h,x+w,f'Z  {mesh.extents[2]:.2f}')


def sheet(doc,rec):
    index=rec['编号'];file=PARTS/'打印件_毫米'/rec['打印文件']
    m=trimesh.load_mesh(file)
    assert m.is_volume and abs(m.bounds[0,2])<.02,file
    dx,dy,dz=m.extents
    scale=min(279/dx,123/dy,108/dz,255/dy,5.5)
    W,H=PAGE
    label(doc,32,554,index,27,True,TEAL)
    label(doc,81,554,rec['零件名称'],25,True)
    label(doc,33,524,'MicroDuck   /   SM30BL   /   42.3 cm 缩小版左脚',11,color=MID)
    label(doc,W-33,557,'零件尺寸图   /   单位 mm',13,True,align='right')
    label(doc,W-33,524,rec['打印文件']+'    ·    打印 1 件',10,color=MID,align='right')
    line(doc,32,509,W-32,509,TEAL,1.2)
    for x,y,text in [(34,484,'俯视   XY'),(443,484,'轴测视图'),(34,304,'正视   XZ'),(443,304,'右视   YZ')]:
        label(doc,x,y,text,10,True,TEAL)
    line(doc,415,138,415,496,HAIR,.45)
    line(doc,32,330,W-32,330,HAIR,.45)
    panel(doc,m,'xy',(197,409),scale,('y',))
    panel(doc,m,'xz',(197,225),scale,('x','z'))
    panel(doc,m,'yz',(615,225),scale)
    u,v=map(lambda a:np.array(a,dtype=float),VIEWS['iso'])
    pro=m.vertices@np.column_stack([u/np.linalg.norm(u),v/np.linalg.norm(v)])
    extent=np.ptp(pro,axis=0)
    iso_scale=min(225/extent[0],125/extent[1],scale*1.2)
    panel(doc,m,'iso',(615,406),iso_scale)
    line(doc,32,131,W-32,131,TEAL,.8)
    for j,(title,a,b) in enumerate(NOTES[index]):
        x=33+j*265
        label(doc,x,109,title,10.8,True)
        label(doc,x,88,a,9.1,color=MID)
        label(doc,x,71,b,9.1,color=MID)
    line(doc,32,47,W-32,47)
    label(doc,33,29,'三视图按 STL 的打印方向投影；标注为 CAD 名义尺寸。打印时用毫米，比例 100%。',8.9,color=MID)
    label(doc,W-33,29,f'{index}  /  06',9.3,True,TEAL,'right')
    doc.showPage()


def main():
    for key,name in [('SC','STHeiti Light'),('SCB','STHeiti Medium')]:
        pdfmetrics.registerFont(TTFont(key,'/System/Library/Fonts/'+name+'.ttc',subfontIndex=1))
    dest=HERE/'左脚六件尺寸图.pdf'
    doc=canvas.Canvas(str(dest),pagesize=PAGE,pageCompression=1)
    doc.setTitle('MicroDuck 缩小版左脚 · 六件尺寸图')
    with (PARTS/'打印件尺寸与切片核对.csv').open(encoding='utf-8-sig') as stream:
        rows=list(csv.DictReader(stream))
    assert [r['编号'] for r in rows]==list(NOTES)
    for r in rows:sheet(doc,r)
    doc.save()

if __name__=='__main__':main()
