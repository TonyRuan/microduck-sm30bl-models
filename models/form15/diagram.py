from balance import *
from scipy.spatial.transform import Rotation
import matplotlib;matplotlib.use('Agg')
import matplotlib.pyplot as plt, matplotlib.font_manager as fm
from matplotlib.patches import Polygon
font=fm.FontProperties(fname='/System/Library/Fonts/STHeiti Medium.ttc')
fig,axs=plt.subplots(2,1,figsize=(8.65,8.2),dpi=165)
paper='#faf9f3';ink='#153843';ocean='#007774';clay='#ac441a'
fig.patch.set_facecolor(paper)
def text(x,y,s,size,color=ink,align='left'):
    fig.text(x,y,s,fontproperties=font,fontsize=size,color=color,ha=align)
text(.05,.94,'同一只鸭子，怎样用头颈撑地更省力？',19)
text(.05,.895,'颈根角度都为 −10°。青点为颈根轴，横线标出喙部支撑力对颈根轴的水平力臂。',10.3)
s=pose_duck('simple');res=[]
for i,(ax,case)in enumerate(zip(axs,[read(D/'data/simple_support.json')[4],read(D/'data/simple_tip.json')[24]])):
    n,h=case['n'],case['h'];s.pose(k=case['leg'],n=n,h=h)
    q=np.array(case['pose']);R=Rotation.from_quat(np.roll(q[3:7],-1)).as_matrix()
    off=q[:3]*1000-R@np.array([0.,0.,180.]);com=s.com@R.T+off
    pivot=s.origins[6]@R.T+off
    palette={'trunk':'#819797','skin/lower_bill':'#eda94f','skin/left_foot':'#e9ab58','skin/right_foot':'#e9ab58','guard':'#048c81','skin/head_L':'#ccddde','skin/head_R':'#ccddde','skin/face':'#537485','left_shin':'#47958f','right_shin':'#47958f'}
    for j,k in sorted(enumerate(s.names),key=lambda v:int(v[1]in palette)+2*int(v[1]=='guard')):
        z=s.pts(k)@R.T+off;p=z[:,[0,2]]
        if np.ptp(p,axis=0).min()<.1:continue
        ax.add_patch(Polygon(p[ConvexHull(p).vertices],facecolor=palette.get(k,'#d1dadc'),edgecolor='#486477',lw=.38,alpha=.98))
    ax.axhline(0,color=ink,lw=1.3)
    ax.plot(com[0],com[2],'o',ms=6,color=ink)
    ax.annotate('',xy=(com[0],0),xytext=(com[0],com[2]),arrowprops=dict(arrowstyle='->',lw=1.35,color=ink,ls=':'))
    for name in ['guard','foot']:
        g=[c for c in case['raw']if name in c['name']]
        F=sum(c['force_N'][2]for c in g);x=sum(c['force_N'][2]*c['xyz_mm'][0]for c in g)/F
        ax.annotate('',xy=(x,7+F*2.4),xytext=(x,0),arrowprops=dict(arrowstyle='-|>',lw=2.65,color=clay))
        ax.text(x,-8,f'{F:.1f} N',ha='center',va='top',size=10.5,color=clay,weight='bold')
        if name=='guard':
            dx=x-pivot[0];res.append(dict(hip=case['leg'][0],knee=case['leg'][1],head=h,neck=n,lever_mm=dx,reaction_N=F,ground_moment_Nm=dx*F*.001,motor_Nm=abs(case['neck'])))
            ax.plot([x,x],[48,164],lw=1.2,ls='--',color=clay)
            ax.plot(pivot[0],pivot[2],'o',ms=7,color=ocean)
            ax.plot([pivot[0],pivot[0]],[pivot[2],164],lw=1.2,ls='--',color=ocean)
            ax.annotate('',xy=(x,160),xytext=(pivot[0],160),arrowprops=dict(arrowstyle='<->',lw=1.45,color=ocean))
            ax.text((x+pivot[0])/2,167,f'{dx:.0f} mm',color=ink,weight='bold',ha='center',size=10.3)
    ax.set_xlim(com[0]-264,com[0]+264);ax.set_ylim(-28,211);ax.set_aspect('equal');ax.axis('off')
    y=.826-.374*i
    text(.05,y,['原站立腿角前趴','调整髋、膝和头俯仰'][i],12.5,clay if not i else ocean)
    text(.36,y,f"髋 {case['leg'][0]}°  膝 {case['leg'][1]:+}°  头 {h:+}°",9.7)
    text(.95,y,f"颈根  {abs(case['neck']):.3f} N·m",12,clay if not i else ocean,'right')
text(.05,.038,'侧视凸包投影，标注左腿角度。黑点为质心。结果含自重，按静态有利分载估算，尚未验证连续起身。',9.35)
fig.subplots_adjust(left=.038,right=.962,bottom=.082,top=.813,hspace=.105)
fig.savefig(D/'contact.png')
print(res);save(D/'data/simple_levers.json',res)
