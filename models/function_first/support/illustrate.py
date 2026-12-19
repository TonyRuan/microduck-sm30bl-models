from with_guard import *
import matplotlib.pyplot as plt
import matplotlib.font_manager as fm
from matplotlib.patches import Polygon
font=fm.FontProperties(fname='/System/Library/Fonts/STHeiti Medium.ttc')
caseFiles=[('stock','0_0_0','闭喙前趴  ·  下喙与腰梁'),('stock','-10_0_0','腰梁离地  ·  下喙与双脚'),('guard','-10_0_0','改用支撑弓  ·  下喙悬空')]
fig,axs=plt.subplots(3,1,figsize=(8.5,11.4),dpi=120)
last=None
for ax,(tag,k,subtitle) in zip(axs,caseFiles):
    if last!=tag:d=Duck(bracket if tag=='guard' else ());last=tag
    a=read(D/(tag+'.json'))['cases'][k]
    d.pose(n=int(k.split('_')[0]))
    q=np.array(a['pose_qpos']);R=Rotation.from_quat(np.roll(q[3:7],-1)).as_matrix()
    off=q[:3]*1000-R@np.array([0.,0.,180.])
    palette={'trunk':'#749797','skin/lower_bill':'#d69b14','skin/left_foot':'#50898b','skin/right_foot':'#50898b','guard':'#05687c','skin/head_L':'#bad4db','skin/head_R':'#bad4db','skin/face':'#7898ab'}
    for i,key in sorted(enumerate(d.names),key=lambda t: int(t[1] in palette)+2*int(t[1]=='guard')):
        xyz=d.pts(key)@R.T+off
        p=xyz[:,[0,2]]
        if np.ptp(p,axis=0).min()<.1:continue
        ax.add_patch(Polygon(p[ConvexHull(p).vertices],facecolor=palette.get(key,'#b7c2ce'),edgecolor='#486477',lw=.46,alpha=.93))
    com=R@np.array(a['com_mm'])+off;ax.plot(com[0],com[2],'o',ms=6,color='#9b3918')
    ax.annotate('',xy=(com[0],0),xytext=(com[0],com[2]),arrowprops=dict(arrowstyle='->',lw=1.5,color='#9b3918',ls=':'))
    ax.axhline(0,color='#172331',lw=1.4)
    groups={}
    sol=a['paired']['results'][0]
    for c in sol['contacts']:
        name=c['name']
        if name.endswith('_foot'):name='feet'
        f=c['force_N'][2]
        groups[name]=groups.get(name,np.zeros(2))+np.array([f,f*c['xyz_mm'][0]])
    for key,(f,w) in groups.items():
        x=w/f
        ax.annotate('',xy=(x,12+f*1.8),xytext=(x,0),arrowprops=dict(arrowstyle='-|>',lw=2.3,color='#823230'))
        ax.text(x,-9,f'{f:.1f} N',ha='center',va='top',size=10.3,color='#823230',weight='bold')
    ax.set_xlim(com[0]-249,com[0]+291);ax.set_ylim(-31,237);ax.set_aspect('equal');ax.axis('off')
    ax.text(.0,1.03,subtitle,ha='left',transform=ax.transAxes,fontproperties=font,fontsize=13.5,color='#123646')
    ax.text(1.,1.03,f"峰值  {sol['min_peak_nm']:.3f} N·m",ha='right',transform=ax.transAxes,fontproperties=font,fontsize=12,color='#963015')
fig.subplots_adjust(left=.04,right=.97,bottom=.03,top=.96,hspace=.22)
fig.savefig(D/'support.png')
