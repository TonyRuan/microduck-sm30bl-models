from utils import *
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.font_manager import FontProperties
from matplotlib.patches import Rectangle
font=FontProperties(fname='/System/Library/Fonts/STHeiti Medium.ttc')
colors=['#f2b18d','#21827a','#354f62']
paper='#f8f7f1';ink='#152d39';sky='#617480'
def txt(x,y,msg,fs=18,c=ink,**kw):fig.text(x,y,msg,fontproperties=font,color=c,size=fs,ha=kw.pop('ha','left'),va='center',**kw)
def tip(ax,coords,msg):
 ax.annotate(msg,xy=coords,xytext=(0,45),textcoords='offset points',ha='center',color=ink,fontproperties=font,size=14,arrowprops=dict(arrowstyle='->',color=ink,lw=1.5),bbox=dict(facecolor=paper,pad=3,edgecolor='none',alpha=.96))
def section(ax,m,x,color):
 q=m.section(plane_origin=[x,0,0],plane_normal=[1,0,0])
 curves=sorted([v[:,1:]for v in q.discrete],key=lambda w:-np.prod(np.ptp(w,axis=0)))
 for v in curves:
  if np.max(v[:,0])<ax.get_xlim()[0] or np.min(v[:,0])>ax.get_xlim()[1] or np.max(v[:,1])<ax.get_ylim()[0]or np.min(v[:,1])>ax.get_ylim()[1]:continue
  ax.fill(*v.T,fc=color,ec=color,lw=.5)
new=tm.load(D/'cad/trunk.stl')
fig=plt.figure(figsize=(13.8,7.9),facecolor=paper)
txt(.052,.932,'右髋  /  腰梁让位剖面',24)
txt(.944,.932,'SM30BL     ·     两侧对称让位',14,sky,ha='right')
for x,m,c in zip([.055,.254,.45],['去除的材料','保留的腰梁','驱动板或插头'],colors):
 fig.add_artist(Rectangle((x,.844),.017,.024,transform=fig.transFigure,fc=c))
 txt(x+.025,.855,m,14)
for i,(key,y,r,x0,ys,zs,caption) in enumerate([('F03_drive_cheek',-5.98562842,8.55119808,40.075,-16.585,146.06,'前侧  /  驱动板'),('rear_plugs',6.,0.,-22.31,-13.08,134.,'后侧  /  横滚舵机插头')]):
 ax=fig.add_axes([.055+.46*i,.222,.43,.463]);ax.set_facecolor('#e8eeeb')
 ax.set_xlim(ys-5.5,ys+5.5);ax.set_ylim(zs-3.25,zs+3.25);ax.set_aspect('equal')
 keyid=g.names.index('right_hip_roll/'+key)
 with np.load(R/'fit_42/training/cad_guard/triangles.npz')as ar:
  part=tm.Trimesh(ar[f'v{keyid}'],ar[f'f{keyid}']).apply_transform(rot(10,y)@rot(11,r))
 for u,c in zip([stock,new,part],colors):section(ax,u,x0,c)
 ax.scatter([ys],[zs],s=220,marker='o',lw=1.3,facecolor='none',edgecolor='#e22f22',zorder=5)
 txt(.055+.46*i,.773,caption,17);txt(.055+.46*i,.722,f'X = {x0:.3f} mm    ·    偏航 {y:+.3f}°，横滚 {r:+.2f}°',13,sky)
 ax.set_xlabel('Y   /   mm',size=11,color=sky);ax.set_ylabel('Z   /   mm' if i==0 else '',size=11,color=sky)
 for s in ax.spines.values():s.set_visible(False)
 ax.tick_params(colors=sky,labelsize=10)
 txt(.055+.46*i,.112,['原腰梁有干涉，新腰梁净距 1.565 mm','原净距 0.364 mm，新腰梁净距 1.291 mm'][i],16)
txt(.055,.047,'红圈标出原间隙不足的位置。净距按完整三维网格计算，剖面用于说明去料位置。图中插头为近似外形，未计软线。',13,sky)
fig.savefig(D/'sections.png',dpi=115,facecolor=paper)
