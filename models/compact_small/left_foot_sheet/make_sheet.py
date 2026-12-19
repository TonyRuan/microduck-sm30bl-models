"""Orthographic left foot exploded sheet from the released 42.3 cm assembly."""
from pathlib import Path
import json
import warnings

import matplotlib as mpl
mpl.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager as fm
from matplotlib.collections import LineCollection
from matplotlib.patches import Circle, PathPatch, Rectangle
from matplotlib.path import Path as DrawPath
import numpy as np
from numba import njit
from scipy.ndimage import distance_transform_edt
from skimage.measure import find_contours, approximate_polygon
import trimesh

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
PARTS = json.loads((ROOT/'compact_small/outputs/assembly/parts.json').read_text())
PDF = HERE/'左脚踝爆炸图.pdf'
PNG = HERE/'左脚踝爆炸图.png'
mpl.rcParams['pdf.fonttype'] = 42
mpl.rcParams['path.simplify'] = False
FONTS = [fm.FontProperties(fname='/System/Library/Fonts/STHeiti Light.ttc'),
         fm.FontProperties(fname='/System/Library/Fonts/STHeiti Medium.ttc')]
# The camera looks at the outside of the robot's left leg. +Y is the drive side.
front = np.array([.88,.58,.48]); front /= np.linalg.norm(front)
right = np.cross([0,0,1], front); right /= np.linalg.norm(right)
up = np.cross(front,right)
basis = np.array([right,-up,front])
pivot = np.array([-48.959832,76.9,40.047952])
origin = np.array([379.,345.])
scale = 2.54
E = '#183832'
M = '#49655e'
FAINT = '#b0c1b9'
TAUPE = '#977044'
paper='#fbfaf5'
layout = {
 'left_foot': ((0,0,-90),'#dbaa76'),
 'F02_moving_fork': ((0,0,-44),'#a5c8bc'),
 'F03_drive_cheek': ((0,85,0),'#aacabc'),
 'F01_fixed_saddle': ((0,0,0),'#b6d3c6'),
 'F04_bearing_cover': ((0,-53,0),'#a4c5b7'),
 'left_shin': ((0,-8,41),'#b0ccbc'),
 'REF_MR105ZZ': ((0,-29,0),'#b6b8b3'),
 'REF_5x3p2x8_sleeve': ((0,-82,0),'#b6b8b3'),
 'REF_SM30BL_horn': ((0,58,0),'#b6b8b3'),
}
printed={
 '01':('左脚掌','left_foot'),
 '02':('活动叉架','F02_moving_fork'),
 '03':('驱动臂','F03_drive_cheek'),
 '04':('固定座','F01_fixed_saddle'),
 '05':('轴承压盖','F04_bearing_cover'),
 '06':('左小腿连杆','left_shin'),
}

@njit
def raster(verts,faces,tones,nx,ny):
    depth=np.full((ny,nx),-1e8)
    labels=np.zeros((ny,nx),dtype=np.uint8)
    for n,t in enumerate(faces):
        a,b,c=verts[t[0]],verts[t[1]],verts[t[2]]
        det=(b[1]-c[1])*(a[0]-c[0])+(c[0]-b[0])*(a[1]-c[1])
        if abs(det)<1e-8: continue
        x0=max(0,int(np.ceil(min(a[0],b[0],c[0]))))
        x1=min(nx-1,int(np.floor(max(a[0],b[0],c[0]))))
        y0=max(0,int(np.ceil(min(a[1],b[1],c[1]))))
        y1=min(ny-1,int(np.floor(max(a[1],b[1],c[1]))))
        for y in range(y0,y1+1):
            for x in range(x0,x1+1):
                p=((b[1]-c[1])*(x-c[0])+(c[0]-b[0])*(y-c[1]))/det
                q=((c[1]-a[1])*(x-c[0])+(a[0]-c[0])*(y-c[1]))/det
                if p<-.000001 or q<-.000001 or p+q>1.000001: continue
                z=p*a[2]+q*b[2]+(1-p-q)*c[2]
                if z>depth[y,x]:
                    depth[y,x]=z
                    labels[y,x]=tones[n]
    return depth,labels

def ringpath(mask,shift,dpi):
    contours=find_contours(mask.astype('uint8'), .5)
    curves=[];flags=[]
    for ring in contours:
        rr=approximate_polygon(ring,tolerance=.78)
        if len(rr)<4:continue
        points=rr[:,::-1]/dpi+shift
        curves.extend(points)
        codes=[DrawPath.LINETO]*len(points)
        codes[0]=DrawPath.MOVETO;codes[-1]=DrawPath.CLOSEPOLY
        flags.extend(codes)
    if not flags:return None
    return DrawPath(np.array(curves),np.array(flags))

def mesh_for(key):
    part=next(p for p in PARTS if p['part']==key and (p['name']=='left_ankle__'+key or p['name']==key))
    m=trimesh.load_mesh(ROOT/part['mesh'])
    m.apply_transform(part['matrix'])
    return m

def proj(xyz):
    return origin+((xyz-pivot)@basis[:2].T)*scale

INSIDE={}

def on_face(name, near):
    pts=INSIDE[name]
    return pts[np.argmin(np.sum((pts-near)**2,axis=1))]

def draw_body(ax,key,offset,col):
    raw=mesh_for(key)
    xyz=raw.vertices+np.array(offset)
    v2=proj(xyz)
    corners=np.vstack([v2.min(axis=0),v2.max(axis=0)])
    # Vector regions are traced on a fine depth buffer. Hidden facets and edges
    # have been culled before drawing the true CAD silhouettes and hole outlines.
    dpi=3.0
    shift=np.floor(corners[0])-2
    buf=np.column_stack([(v2-shift)*dpi,xyz@front])
    nc=np.ceil(buf[:,:2].max(axis=0)).astype(int)+5
    lamp=.48*right+.72*up+.7*front;lamp/=np.linalg.norm(lamp)
    light=raw.face_normals@lamp
    tones=np.asarray(1+np.digitize(light,[-.25,.20,.58,.79]),dtype=np.uint8)
    depth,lab=raster(buf,raw.faces,tones,int(nc[0]),int(nc[1]))
    rgb=np.asarray(mpl.colors.to_rgb(col))
    colors=[rgb*.66, rgb*.82, rgb, rgb*.74+np.ones(3)*.26, rgb*.53+np.ones(3)*.47]
    INSIDE[key]=np.argwhere(distance_transform_edt(lab>0)>dpi*1.45)[:,::-1]/dpi+shift
    full=ringpath(lab>0,shift,dpi)
    ax.add_patch(PathPatch(full,facecolor=colors[0],edgecolor='none'))
    for k,color in enumerate(colors[1:],2):
        path=ringpath(lab>=k,shift,dpi)
        if path is not None: ax.add_patch(PathPatch(path,facecolor=color,edgecolor='none'))
    ax.add_patch(PathPatch(full,facecolor='none',edgecolor=E,lw=.58,joinstyle='round'))
    # Draw material boundaries and edges spanning at least 25 degrees. Samples
    # disappear where either a foreground triangle or another facet hides them.
    selected=raw.face_adjacency_edges[raw.face_adjacency_angles>np.radians(25)]
    segs=[]
    for edge in selected:
        a,b=buf[edge]
        d=b-a
        npix=np.linalg.norm(d[:2])
        if npix<1.5:continue
        along=np.linspace(0,1,max(3,int(npix/1.7)+1))
        pos=a+along[:,None]*d
        ix=np.rint(pos[:,0]).astype(int)
        iy=np.rint(pos[:,1]).astype(int)
        z=depth[iy,ix]
        visible=(z>-1e7)&(z-pos[:,2]<.24)
        starts=np.flatnonzero(visible&~np.r_[False,visible[:-1]])
        ends=np.flatnonzero(visible&~np.r_[visible[1:],False])
        for i,j in zip(starts,ends):
            if j>i:segs.append(pos[[i,j],:2]/dpi+shift)
    ax.add_collection(LineCollection(segs,colors=E,linewidths=.30,alpha=.82,capstyle='round'))
    return corners.round(1)

def line(ax,pts,col=FAINT,lw=.6,dash=None):
    kw={'dashes':dash} if dash else {}
    ax.plot(*np.array(pts).T,color=col,lw=lw,solid_capstyle='round',**kw,zorder=.8 if dash else 2.6)

def txt(ax,x,y,text,size=11,col=E,bold=False,ha='left',va='center'):
    ax.text(x,y,text,fontsize=size,color=col,fontproperties=FONTS[int(bold)],ha=ha,va=va,zorder=4)
def callout(ax,num,center,bend,target):
    target=on_face(printed[num][1],target)
    line(ax,[center,bend,target],E,.75)
    ax.add_patch(Circle(target,1.75,facecolor=E,edgecolor='none',zorder=3))
    ax.add_patch(Circle(center,12.8,facecolor=E,edgecolor=paper,lw=1,zorder=3))
    txt(ax,*center,num,9,'white',True,'center')
def hardware(ax,key,s,xy,bend,target):
    target=on_face(key,target)
    txt(ax,*xy,s,10,TAUPE,True,'center')
    line(ax,[(xy[0],xy[1]-10),bend,target],TAUPE,.65)
    ax.add_patch(Circle(target,1.6,facecolor=TAUPE,edgecolor='none',zorder=3))

def main():
    fig=plt.figure(figsize=(297/25.4,210/25.4),facecolor=paper)
    ax=fig.add_axes([0,0,1,1]);ax.set(xlim=(0,1100),ylim=(778,0));ax.axis('off')
    txt(ax,42,46,'左脚踝爆炸图',25,bold=True)
    txt(ax,42,86,'MicroDuck    /    42.3 cm 缩小版    /    左脚掌至小腿连杆',10,M)
    txt(ax,1058,57,'SM30BL  ·  A/2',14,E,True,'right')
    txt(ax,1058,84,'轴测分解   ·   舵机已移出',9,M,False,'right')
    line(ax,[(42,110),(1058,110)],E,1.05)
    line(ax,[(751,133),(751,705)],FAINT,.65)
    # Former assembly center lines, with the ankle hardware aligned on its
    # true lateral axis and the two outside structural members pulled apart.
    axis0=pivot+np.array([0,-123,0]);axis1=pivot+np.array([0,148,0])
    line(ax,proj(np.vstack((axis0,axis1))),'#83a899',.8,[4,4])
    line(ax,[(378,183),(378,573)],'#adc0b6',.65,[3,4])
    boxes={}
    for k,(delta,color) in layout.items():
        boxes[k]=draw_body(ax,k,delta,color).tolist()
    print(json.dumps(boxes,indent=2))
    callout(ax,'06',(479,141),(452,141),(396,159))
    callout(ax,'04',(502,275),(465,275),(412,314))
    callout(ax,'02',(510,506),(469,506),(423,490))
    callout(ax,'01',(512,638),(481,638),(452,636))
    callout(ax,'03',(686,374),(662,374),(641,399))
    callout(ax,'05',(152,222),(162,222),(183,277))
    hardware(ax,'REF_5x3p2x8_sleeve','金属隔套',(105,352),(105,313),(146,269))
    hardware(ax,'REF_MR105ZZ','MR105ZZ 轴承',(252,399),(252,363),(262,312))
    hardware(ax,'REF_SM30BL_horn','原厂金属舵盘',(578,494),(578,452),(581,410))
    txt(ax,775,146,'打印件',16,bold=True)
    txt(ax,1058,148,'各 1 件',10,M,False,'right')
    for idx,(num,(zh,stl)) in enumerate(printed.items()):
        y=193+idx*52
        ax.add_patch(Circle((791,y+1),11.2,facecolor=E,edgecolor='none'))
        txt(ax,791,y+1,num,8.2,'white',True,'center')
        txt(ax,817,y-5,zh,12,bold=True)
        txt(ax,817,y+14,stl,9,M)
    line(ax,[(775,495),(1058,495)])
    txt(ax,775,524,'两侧共用一根俯仰轴',12,bold=True)
    txt(ax,775,554,'内侧装轴承及 Ø5 × 8 mm 金属隔套。',9)
    txt(ax,775,578,'外侧用 Ø23 mm 四孔舵盘连接驱动臂。',9)
    txt(ax,775,617,'脚掌和小腿分别以四颗 M3×8 低圆头',9)
    txt(ax,775,641,'螺钉和普通 M3 螺母接到对应支架。',9)
    txt(ax,775,682,'其余螺钉、螺母及垫片见随包五金清单。',8.4,M)
    line(ax,[(42,713),(1058,713)],E,.85)
    txt(ax,42,740,'尺寸以零件图和 STL 为准。请按 100% 打印，STL 单位为 mm。',8.8,M)
    txt(ax,1058,740,'左脚   /   分解装配',9,E,True,'right')
    fig.savefig(PDF,format='pdf',facecolor=paper,metadata={'Title':'MicroDuck 左脚踝爆炸图'})
    fig.savefig(PNG,dpi=185,facecolor=paper)
    plt.close(fig)

if __name__=='__main__':main()
