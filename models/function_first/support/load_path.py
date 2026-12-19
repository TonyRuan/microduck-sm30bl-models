from compare import *
import matplotlib;matplotlib.use('Agg')
import matplotlib.pyplot as plt
import matplotlib.font_manager as fm
from matplotlib.patches import Polygon
font=fm.FontProperties(fname='/System/Library/Fonts/STHeiti Medium.ttc')
fig,axs=plt.subplots(3,1,figsize=(8.8,10.5),dpi=165)
paper='#faf9f3';ink='#153843';ocean='#007774';clay='#aa4218'
fig.patch.set_facecolor(paper)
def text(x,y,s,size,color=ink,align='left'):
    fig.text(x,y,s,fontproperties=font,fontsize=size,color=color,ha=align)
text(.05,.953,'撑地时，力传到了哪里？',21)
text(.05,.919,'橙色为颈根传动，青色为支撑弓。箭头标出地面对鸭子的竖直支撑力。',11)
mods=components(True,True,True)+[dict(key='trunk',body='torso',xyz_mm=tm.load(D/'rails/trunk.stl').vertices)]
d=Duck(mods,xml=top/'models/rocker.xml')
data=json.loads((top/'tests/rocker_contact.json').read_text())['poses']
for j,(ax,(n,h,title)) in enumerate(zip(axs,[(-10,0,'腹轨分担载荷'),(-12,0,'腹轨离地，双脚接力'),(-35,10,'头壳先着地，头俯仰过载')])):
    a=next(r for r in data if r['n']==n and r['h']==h and r['solutions'][0]['min_peak_nm'] is not None)
    d.pose(n=n,h=h)
    q=np.array(a['pose']);R=Rotation.from_quat(np.roll(q[3:7],-1)).as_matrix()
    off=q[:3]*1000-R@np.array([0.,0.,180.])
    palette={'trunk':'#537883','skin/lower_bill':'#e3bc5a','skin/left_foot':'#8fabb5','skin/right_foot':'#8fabb5','guard':'#049b92','skin/head_L':'#e3a692' if j==2 else '#b8cfd3','skin/head_R':'#d7e1e3','skin/face':'#7898ab','A':'#e5913a','BC':'#ec8733','D':'#bc5e29'}
    for i,key in sorted(enumerate(d.names),key=lambda t: int(t[1] in palette)+2*int(t[1] in ['guard','BC','A'])):
        xyz=d.pts(key)@R.T+off
        p=xyz[:,[0,2]]
        if np.ptp(p,axis=0).min()<.1:continue
        ax.add_patch(Polygon(p[ConvexHull(p).vertices],facecolor=palette.get(key,'#d1dadc'),edgecolor='#486477',lw=.38,alpha=.97))
    com=R@d.com+off
    ax.plot(com[0],com[2],'o',ms=6,color=ink)
    ax.annotate('',xy=(com[0],0),xytext=(com[0],com[2]),arrowprops=dict(arrowstyle='->',lw=1.4,color=ink,ls=':'))
    ax.axhline(0,color=ink,lw=1.3)
    groups={}
    sol=a['solutions'][0]
    for c in sol['contacts']:
        name=c['name']
        if name.endswith('_foot'):name='feet'
        f=c['force_N'][2]
        groups[name]=groups.get(name,np.zeros(2))+np.array([f,f*c['xyz_mm'][0]])
    print(n,groups,com)
    for key,(f,w) in groups.items():
        x=w/f
        ax.annotate('',xy=(x,7+f*1.9),xytext=(x,0),arrowprops=dict(arrowstyle='-|>',lw=2.55,color=clay))
        ax.text(x,-8,f'{f:.1f} N',ha='center',va='top',size=10.5,color=clay,weight='bold')
    ax.set_xlim(com[0]-283,com[0]+304);ax.set_ylim(-33,211);ax.set_aspect('equal');ax.axis('off')
    y=.865-.261*j
    text(.05,y,f'{j+1:02d}    {title}',14,clay if j==2 else ocean)
    text(.5,y,f'颈根 {n}°   头 {h:+}°',10)
    text(.95,y,f"单机峰值  {sol['min_peak_nm']:.3f} N·m",11.5,clay if j==2 else ink,'right')
text(.05,.035,'15 轴组合版   /   三个独立静力姿态，取最小可行峰值。侧视为凸包投影，未模拟冲击或连续起身。',9.7)
fig.subplots_adjust(left=.04,right=.96,bottom=.068,top=.85,hspace=.32)
fig.savefig(top/'support_load.png')
