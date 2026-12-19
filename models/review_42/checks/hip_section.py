"""Engineering section through the left yaw-roll bridge and saddle, from the revised triangles."""
from revise import *
import matplotlib
matplotlib.use('Agg')
from matplotlib.font_manager import FontProperties
from matplotlib import pyplot as plt
import shapely as sh
from shapely.plotting import plot_polygon
font=FontProperties(fname='/System/Library/Fonts/Hiragino Sans GB.ttc')
n=np.asarray(next(r for r in json.loads((CHECKS.parent/'print/audit/routes.json').read_text()) if r['seq']==17)['direction'])
s=get('left_hip_roll/F01_fixed_saddle')
t=tm.load_mesh(REV/'left_yaw_roll.stl')
ink='#172d35';slate='#617886';red='#cb4133';green='#187269';paper='#f5f6f1'
def section(m):
    result=sh.Polygon()
    for p in m.section([1,0,0],[-13.2,0,0]).discrete:
        if len(p)<4:continue
        result=result.symmetric_difference(sh.Polygon(p[:,1:]).buffer(0))
    return result
fig=plt.figure(figsize=(12,6.5),facecolor=paper)
def label(x,y,txt,size=13,c=ink):
    fig.text(x,y,txt,fontproperties=font,fontsize=size,color=c,va='top')
label(.05,.954,'左髋横滚轴  /  固定座为什么会卡住',22)
label(.05,.881,'装配步骤 17     ·     同一平面剖切     X = -13.2 mm     ·     仅显示两个零件，红色标出实体相交区',12)
for i,dist in enumerate([10,0]):
    x=.05+.486*i
    ax=fig.add_axes([x,.18,.414,.546])
    label(x,.789,['①  沿接口轴距装好位置 10 mm','②  已放到设计位置'][i],15)
    tool=t.copy().apply_translation(n*dist)
    a=section(s);b=section(tool)
    for poly,fill,line in [(a,'#badbd3',green),(b,'#c7d0e3','#516689'),(a&b,'#e44e33',red)]:
        if poly.area<.00001:continue
        plot_polygon(poly,ax=ax,add_points=False,facecolor=fill,edgecolor=line,lw=1.4,zorder=3)
    ax.set_xlim(0,72);ax.set_ylim(117,169);ax.set_aspect('equal')
    for spine in ax.spines.values():spine.set_visible(False)
    ax.set_xticks(range(0,71,10));ax.set_yticks(range(120,170,10));ax.tick_params(length=0,pad=6,labelsize=9,colors=slate);ax.grid(color='#e8efed',zorder=-1)
    if not i:
        ax.annotate('干涉',xy=(32,147.6),xytext=(39,161),color=red,fontproperties=font,fontsize=13,arrowprops={'arrowstyle':'->','color':red,'lw':1.6},zorder=6)
    label(x,.103,['两件三维交叠约 132.75 立方毫米','按 CAD 零位计算，两件无体积交叠'][i],12,red if not i else green)
label(.05,.049,'绿色为 F01 固定座',11,green)
label(.265,.049,'蓝灰色为左髋连接桥 left_yaw_roll',11,'#516689')
label(.637,.049,'平面坐标为 Y、Z，单位 mm',11,slate)
fig.savefig(CHECKS.parent/'assembly/left_hip_section.png',dpi=145)
