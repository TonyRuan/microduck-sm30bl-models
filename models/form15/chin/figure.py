from shape import *
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt, matplotlib.font_manager as fm
from scipy.spatial import ConvexHull
from matplotlib.patches import Polygon
font=fm.FontProperties(fname='/System/Library/Fonts/STHeiti Medium.ttc')
fig,axs=plt.subplots(1,2,figsize=(11.8,5.8),dpi=160)
paper='#faf9f3';ink='#153843';teal='#007874';orange='#daad54'
fig.patch.set_facecolor(paper)
def text(x,y,s,size,c=ink):fig.text(x,y,s,fontproperties=font,fontsize=size,color=c)
text(.04,.908,'固定上喙两角增加圆唇',19)
text(.04,.835,'闭喙时绿色区域先接地。两半壳直接打印成形，无需额外零件。',11)
H=mesh('head_L');L=mesh('lower_bill');P=to_mesh(pad(1));F=mesh('face')
for ax in axs:ax.axis('off');ax.set_aspect('equal')
def section_draw(ax,m,y,color):
 x=m.section([0,1,0],[0,y,0])
 if x is None:return
 for r in sorted(x.discrete,key=lambda v:-np.ptp(v[:,0])):
  ax.add_patch(Polygon(r[:,[0,2]],facecolor=color,edgecolor=ink,lw=.6))
ax=axs[0]
for m,c in [(H,'#cbd5d8'),(F,'#94afb7'),(L,orange),(P,teal)]:section_draw(ax,m,64,c)
a=np.radians(65);n=np.array([np.sin(a),-np.cos(a)])
v=np.array([146.5,336])+6*n
p=np.array([118,198]);ax.plot(p,(v@n-p*n[0])/n[1],color=ink,lw=1.6)
ax.annotate('',xy=v,xytext=v+15*n,arrowprops=dict(arrowstyle='-|>',color='#a7411e',lw=2.3))
ax.set_xlim(87,174);ax.set_ylim(321,374)
text(.052,.748,'侧截面   /   闭喙，头部前倾 65° 时的支撑面',11)
ax=axs[1]
for k in ['head_R','head_L','lower_bill']:
 m=mesh(k); v=m.vertices[:,[0,1]]
 ax.add_patch(Polygon(v[ConvexHull(v).vertices][:,::-1],facecolor='#cbd5d8' if k.startswith('head') else orange,edgecolor=ink,lw=.6))
for s in (1,-1):
 v=to_mesh(pad(s)).vertices[:,[1,0]]
 ax.add_patch(Polygon(v[ConvexHull(v).vertices],facecolor=teal,edgecolor=ink,lw=.7))
ax.annotate('',xy=(-59.12,146),xytext=(59.12,146),arrowprops=dict(arrowstyle='<->',lw=1.45,color=ink))
ax.text(0,150,'118.24 mm',ha='center',color=ink,fontsize=11)
ax.set_xlim(-79,79);ax.set_ylim(73,169)
text(.54,.748,'仰视投影   /   中间通道几何宽度',11)
text(.04,.054,'橙色为原活动下喙。圆唇载荷经上喙传到头壳与支座，薄壳弯曲、冲击和疲劳尚未验证。',10)
fig.subplots_adjust(left=.039,bottom=.135,right=.97,top=.724,wspace=.08)
fig.savefig(D/'lips.png')
