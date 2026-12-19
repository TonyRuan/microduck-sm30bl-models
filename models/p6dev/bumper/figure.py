from prototype import *
import sys
import matplotlib as mpl
mpl.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.font_manager import FontProperties
font=FontProperties(fname='/System/Library/Fonts/Hiragino Sans GB.ttc')
p6=Path(sys.argv[1]).resolve() if len(sys.argv)>1 else D.parent/'P6'
sys.path.insert(0,str(p6/'geom'))
from cadcheck import Guard
g=Guard(p6/'simulation/balance.xml',exact=True)
fig=plt.figure(figsize=(14,7),dpi=138,facecolor='#f7f6f2')
navy='#163348';tpu='#db6029';brass='#bb7e26';dark='#2a5665';teal='#05887c';muted='#587481'
def tx(x,y,t,sz=13,c=navy):
 fig.text(x,y,t,fontproperties=font,fontsize=sz,color=c,va='center')
tx(.035,.937,'颈根弹片试验    /    仅供台架对照',23)
tx(.035,.862,'B66 用原颈前板下方的两个孔固定。弹片绕开 F02，在腰梁前壁滑动。',13,muted)
tx(.766,.927,'MICRODUCK   /   P6   LAB',15,teal)
def section(a,y=-3):
 v=a.vertices[:,[0,2,1]].copy();v[:,2]*=-1
 b=md.Manifold(md.Mesh64(np.array(v,dtype='f8'),np.array(a.faces,dtype='u8')))
 return b.slice(-y).simplify(.035).to_polygons()
def plot_mesh(ax,m,color):
 curves=section(m)
 for v in sorted(curves,key=lambda v:-abs(np.sum(v[:,0]*np.roll(v[:,1],1)-v[:,1]*np.roll(v[:,0],1)))):
  s=np.sum(v[:,0]*np.roll(v[:,1],1)-v[:,1]*np.roll(v[:,0],1))
  ax.fill(*v.T,color=color if s<0 else 'white',lw=.65,edgecolor=navy)
def init(ax):
 for e in ax.spines.values():e.set_visible(False)
 ax.tick_params(length=0,labelsize=10,labelcolor=muted)
ax0=fig.add_axes([.035,.193,.254,.54]);ax1=fig.add_axes([.298,.193,.254,.54])
for ang,ax in ((0,ax0),(-53,ax1)):
 init(ax);ax.set_xticks([]);ax.set_yticks([])
 ax.set_xlim(33,101);ax.set_ylim(164,239);ax.set_aspect('equal')
 for name,color in [('trunk','#9fb6bf'),('neck_pitch/F02_moving_fork',dark),('neck_pitch/REF_SM30BL_case','#d7dfe2'),('neck_pitch/F01_fixed_saddle','#9ba6ab'),('neck_front',teal)]:
  k,node,v,f=g.raw[g.names.index(name)]
  a=tm.Trimesh(rot(v,ang if node==6 else 0),f)
  plot_mesh(ax,a,color)
 q,t=next((q,t) for q,t in sequence('B66','TDS_fit') if q==ang)
 a=bumper(t[2],6.6,ang)
 plot_mesh(ax,a,tpu)
 ax.scatter([C[0]],[C[2]],s=35,color=navy,zorder=20)
tx(.061,.771,'0°   弹片未受力',14)
tx(.325,.771,'-53°   圆头压住腰梁',14)
tx(.052,.147,'橙色为 TPU 弹片，青色为颈前板，深蓝色为 F02，浅蓝色为腰梁。',11,muted)
ax=fig.add_axes([.605,.29,.354,.404]);init(ax)
ax.set_ylim(0,.9);ax.set_xlim(30,55)
ax.set_yticks([0,.2,.4,.6,.8]);ax.grid(axis='y',color='#e1e9eb')
ax.axhspan(.4,.6,xmin=.6,xmax=.92,color='#e0efe5')
with (D/'checks/torque.csv').open()as f:rows=list(csv.DictReader(f))
for i,(label,field,title,col) in enumerate([('linear','Nm','初始模量近似',brass),('TDS_fit','Nm','按拉伸点拟合，忽略摩擦',teal),('TDS_fit','return_mu015_Nm','另扣除摩擦功，假设摩擦系数 0.15',tpu)]):
 vals=[(-float(r['q_deg']),float(r[field]))for r in rows if r['model']==label and r['trial']=='B66' and float(r['q_deg'])<=-30]
 ax.plot(*zip(*vals),color=col,linewidth=2.4)
 tx(.61,.198-i*.047,'—   '+title,11,col)
tx(.597,.773,'B66 回正力矩估算    /    N·m',14)
tx(.74,.238,'低头角度绝对值  /  °',10,muted)
tx(.035,.052,'阴影为预期工作区。安装板柔度、摩擦与材料滞后均需实测。此件尚未纳入 P6 整机。',11,muted)
fig.savefig(D/'experiment.png')
