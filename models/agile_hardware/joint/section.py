"""Section the actual as-exported CAD STL files. Units mm. White regions are voids."""
from pathlib import Path
import json
import trimesh as tm
import numpy as np
from shapely.geometry import Polygon
from shapely import orient_polygons
import matplotlib as mpl
import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.path import Path as DrawPath
from matplotlib.patches import PathPatch
import sys
D=Path(__file__).resolve().parent
base=D.parents[1]
def cross(mesh,idx,offset):
    axis=np.eye(3)[idx]
    curves=mesh.section(axis,axis*offset)
    assert curves.is_closed
    S=Polygon()
    for path in curves.discrete:
        ring=Polygon(np.delete(path,idx,axis=1)).buffer(0)
        S=S.symmetric_difference(ring)
    return S
def draw(shape,color,ax,edge='none',hatch=None):
    if shape.area<1e-5:return
    if shape.geom_type=='Polygon':
        s=orient_polygons(shape)
        path=DrawPath.make_compound_path(*(DrawPath(np.array(r.coords)) for r in [s.exterior,*s.interiors]))
        ax.add_patch(PathPatch(path,facecolor=color,edgecolor=edge,lw=.8,hatch=hatch))
    else:
        for s in shape.geoms:draw(s,color,ax,edge,hatch)
font=Path('/System/Library/Fonts/STHeiti Medium.ttc')
if font.exists():
    font_manager.fontManager.addfont(font)
    mpl.rcParams.update({'font.family':font_manager.FontProperties(fname=font).get_name()})
fig=plt.figure(figsize=(13,6.25),dpi=155,facecolor='#f7f9fb')
fig.text(.05,.91,'SM30BL   /   关节减重剖面',fontsize=21,color='#122b3b')
fig.text(.953,.917,'蓝绿色为保留材料    ·    橙色斜线为新开窗口',ha='right',fontsize=12,color='#365164')
stats={}
for i,(name,src,idx,cut,lim_x,lim_y,title,subtitle) in enumerate([
 ('F01_fixed_saddle','compact_small/outputs/joint/parts',0,16,(-25,6),(3,31),'F01   固定座局部 · 两侧对称','X = 16 mm    |    6.8 mm 圆角方孔转 45°'),
 ('F02_moving_fork','fit_42/servo/parts',2,-13.4,(-12,12),(-9,26),'F02   动叉 · 从动支承侧','Z = −13.4 mm    |    6 × 9 mm 长圆孔')]):
    ax=fig.add_axes([.035+i*.47,.125,.45,.62])
    ax.set_xlim(lim_x);ax.set_ylim(lim_y);ax.axis('off');ax.set_aspect('equal')
    old=cross(tm.load_mesh(base/src/(name+'.stl')),idx,cut)
    new=cross(tm.load_mesh(D/'cad'/(name+'.stl')),idx,cut)
    relief=old.difference(new).buffer(0)
    assert new.difference(old).area<1e-6
    cutout=max(getattr(relief,'geoms',[relief]),key=lambda s:s.area)
    holes=[Polygon(h) for h in old.interiors]
    from shapely import Point
    if i==0:
        assert len(holes)==4
        ports=[Point(y,z) for y in (-16,-4) for z in (11,23)]
        assert min(cutout.distance(q) for q in ports)>5.08
    else:
        assert len(holes)==1 and cutout.bounds[0]>=-3.001 and cutout.bounds[2]<=3.001
    clearance=min(cutout.distance(h) for h in holes)
    assert clearance>(1.73 if not i else 4.2)
    draw(new,'#177776',ax,'#12535a')
    draw(relief,'#ffebd7',ax,'#dc7121','////')
    stats[name]={'axis':'xyz'[idx],'section_mm':cut,'hex_gap_at_section_mm':clearance,'cut_area_mm2':relief.area,'added_area_mm2':new.difference(old).area}
    fig.text(.26+i*.47,.815,title,ha='center',color='#163a4b',fontsize=15)
    fig.text(.26+i*.47,.768,subtitle,ha='center',color='#365164',fontsize=11)
    if i==0:
        fig.text(.26,.067,'保留四个螺母座，窗口到螺母腔至少 1.73 mm',ha='center',color='#203e51',fontsize=11)
    else:
        fig.text(.73,.067,'两边各留 4.8 mm，轴套座与折弯根部保留',ha='center',color='#203e51',fontsize=11)
fig.savefig(D/'section.png')
(D/'section.json').write_text(json.dumps(stats,indent=2)+'\n')
