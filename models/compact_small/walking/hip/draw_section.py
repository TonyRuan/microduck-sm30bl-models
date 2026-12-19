"""Make a section through the original left-hip grazing point (engineering units mm)."""
from pathlib import Path
import json
import numpy as np
import trimesh
import manifold3d as md
from shapely.geometry import Polygon, GeometryCollection
from matplotlib import pyplot as plt, font_manager
from matplotlib.patches import Polygon as Patch, Rectangle

HERE=Path(__file__).resolve().parent
SIM=HERE.parents[1]/'simulation'
if Path('/System/Library/Fonts/STHeiti Medium.ttc').is_file():
    font_manager.fontManager.addfont('/System/Library/Fonts/STHeiti Medium.ttc')
    plt.rcParams['font.family']=font_manager.FontProperties(fname='/System/Library/Fonts/STHeiti Medium.ttc').get_name()
plt.rcParams['axes.unicode_minus']=False
from build_relief import solid


def section(mesh,z):
    result=GeometryCollection()
    for loop in solid(mesh).slice(z).to_polygons():
        result=result.symmetric_difference(Polygon(loop))
    return result


def paint(ax,geom,fill):
    for g in getattr(geom,'geoms',[geom]):
        if g.geom_type != 'Polygon':
            continue
        ax.add_patch(Patch(np.array(g.exterior.coords),facecolor=fill,edgecolor=fill,linewidth=.3))
        for h in g.interiors:
            ax.add_patch(Patch(np.array(h.coords),facecolor='#f4f3ed',edgecolor='none'))


def main():
    raw=trimesh.load_mesh(SIM/'model/assets/trunk.stl')
    new=trimesh.load_mesh(HERE/'trunk.stl')
    guard=json.loads((SIM/'cad_guard/geometry.json').read_text())
    idx=[s['name'] for s in guard['components']].index('left_hip_roll/F01_fixed_saddle')
    with np.load(SIM/'cad_guard/triangles.npz') as arr:
        saddle=trimesh.Trimesh(vertices=arr[f'v{idx}'],faces=arr[f'f{idx}'],process=True)
    z=140.600
    original,revised,obstacle=[section(m,z) for m in (raw,new,saddle)]
    witness=(-16.11105,11.45205)
    fig,axes=plt.subplots(1,2,figsize=(9,3.8),dpi=150)
    fig.patch.set_facecolor('#f4f3ed')
    for num,ax in enumerate(axes):
        ax.set_facecolor('#f4f3ed')
        if num: paint(ax,original.difference(revised),'#db8667')
        paint(ax,revised if num else original,'#587c76')
        paint(ax,obstacle,'#d2ac4c')
        ax.set(xlim=(-21,-11),ylim=(7.25,15.75),aspect='equal',xlabel='X / mm')
        if num==0:
            ax.set_ylabel('Y / mm')
            ax.plot(*witness,'o',mfc='none',mec='#343c44',mew=1.2,ms=10)
        ax.set_title('修改前 · 近零位擦碰点' if not num else '修改后 · 左髋局部让位',fontsize=14,pad=8)
        ax.tick_params(colors='#536160',labelsize=8)
        for sp in ax.spines.values():sp.set_color('#b7c4bc')
    fig.legend(handles=[Rectangle((0,0),1,1,color=c,label=s) for c,s in [('#587c76','躯干'),('#d2ac4c','髋固定座'),('#db8667','去除的材料')]],
               loc='lower center',ncol=3,frameon=False,fontsize=10,bbox_to_anchor=(.5,.03))
    fig.suptitle('近零位左髋横截面  ·  CAD 高度 Z = 140.600 mm',fontsize=14,y=.98)
    fig.subplots_adjust(left=.08,right=.97,top=.79,bottom=.23,wspace=.18)
    fig.savefig(HERE/'hip_section.png',facecolor=fig.get_facecolor(),bbox_inches='tight',pad_inches=.15)


if __name__=='__main__':
    main()
