from base import *
import matplotlib as mpl
mpl.use('Agg')
import matplotlib.pyplot as p
from matplotlib.collections import PolyCollection
from matplotlib.font_manager import FontProperties
from matplotlib.patches import Rectangle,Circle
mpl.rcParams['font.sans-serif']=['PingFang SC','Arial Unicode MS','Heiti TC','DejaVu Sans']
fig,axs=p.subplots(1,3,figsize=(15,5),gridspec_kw=dict(width_ratios=[1.3,1.4,1]))
for ax in axs:
 ax.set_aspect('equal');ax.tick_params(labelsize=7);ax.set_facecolor('#f6f8fa')
 for sp in ax.spines.values():sp.set_visible(False)
def plot(ax,m,axes,c):
 ax.add_collection(PolyCollection(m.triangles[:,:,axes],facecolors=c,linewidth=0,antialiased=False))
for j,ax in enumerate(axs[:2]):
 for n,c in [('head_R','#c3d0d7'),('head_L','#d0dce2'),('face','#263940'),('lower_bill','#e4a241'),('head_carrier','#47798c'),('guard','#00877e'),('bolts','#9a413b')]:
  plot(ax,tr.load_mesh(D/'cad'/f'{n}.stl') if n in ('guard','bolts','head_R') else mesh(n),[0,2 if j else 1],c)
 ax.autoscale_view()
axs[0].set_title('底视图    164 mm 净开口')
axs[0].plot([155,155],[87,-87],'o',color='#d74724',ms=5)
axs[1].set_title('右视图    固定弓绕过活动喙')
axs[1].plot([155,155],[302,434],'--',color='#9a413b',lw=1)
axs[1].annotate('R8 触地端',(155,320),(86,295),arrowprops=dict(arrowstyle='->'))
a=axs[2];a.set_title('单孔轴向剖面    示意')
def rect(x,y,w,h,c):a.add_patch(Rectangle((x,y),w,h,color=c,lw=0))
for x,y,w,h,c,t in [(-7,311.217,14,15,'#00877e','15 mm 横梁'),(-2.75,326.217,5.5,12,'#cc8b49','12 mm 铝隔套'),(-7,338.217,14,3.5,'#47798c','3.5 mm 承压座'),(-7,341.717,14,5,'#59747f','F01 与原螺母')]:
 rect(x,y,w,h,c);a.text(8,y+h/2,t,fontsize=9,va='center')
rect(-3,342.6,6,2.4,'#202c32')
rect(-1.5,311.217,3,35,'#9a413b');rect(-2.85,309.567,5.7,1.65,'#9a413b')
for x in (-7,3.6):rect(x,329.22,3.4,1.2,'#a4b6bf')
a.text(-6,306.8,'M3 × 35   自下向上',fontsize=10)
a.set(xlim=(-9,28),ylim=(304,348));a.set_xticks([])
fig.suptitle('闭喙辅助支撑弓     •     头部中立装配坐标 / mm',fontsize=15)
fig.tight_layout();fig.savefig(D/'assembly.png',dpi=145,bbox_inches='tight',pad_inches=.2)
