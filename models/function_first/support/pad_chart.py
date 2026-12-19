from pathlib import Path
import csv,json,matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt, matplotlib.font_manager as fm
base=Path(__file__).resolve().parents[1]
font=fm.FontProperties(fname='/System/Library/Fonts/STHeiti Medium.ttc')
rows=list(csv.DictReader((base/'tests/compliance.csv').open()))
paper='#faf9f3';ink='#153843';blue='#496e86';teal='#007774';clay='#b34921'
fig,axs=plt.subplots(2,1,figsize=(9.5,7.4),dpi=160)
fig.patch.set_facecolor(paper)
def text(x,y,s,size,c=ink):fig.text(x,y,s,fontproperties=font,fontsize=size,color=c)
text(.07,.93,'腹部离地时，接触面的软硬会改变受力',19)
text(.07,.882,'每组沿用同一套关节。上图看载荷转移，下图给左脚前端加入 0.1 mm 高差。',11)
for x,k,c in [(.07,'硬接触',blue),(.29,'仅腹轨加软垫',clay),(.57,'腹轨、脚前端和支撑弓均可压缩',teal)]:text(x,.824,'━  '+k,11,c)
for ax,suffix,key in zip(axs,['','_L'],['guard_N','peak_Nm']):
    ax.set_facecolor(paper)
    ax.tick_params(colors=ink,length=0,pad=7)
    for border in ax.spines.values():border.set_visible(False)
    ax.grid(axis='y',color='#d4dbd5',lw=.7)
    for label,c in [('rigid',blue),('soft_pad',clay),('equal12',teal)]:
        s=[r for r in rows if r['case']==label+suffix]
        ax.plot([float(r['n'])for r in s],[float(r[key])for r in s],color=c,lw=2.4)
    ax.set_xlim(-10,-16)
    ax.set_ylabel('支撑弓合力  /  N' if not suffix else '最大舵机需求  /  N·m',fontproperties=font,color=ink,fontsize=11)
axs[1].axhline(.980665,color=ink,ls='--',lw=1.1)
axs[1].text(-10.08,1.032,'0.981 N·m',color=ink,fontsize=10)
axs[1].set_xlabel('颈根角度  /  °',fontproperties=font,fontsize=11,color=ink)
text(.07,.035,'六点线性弹性支撑估算，头俯仰为零，忽略冲击与摩擦。软接触假设每处 12 N/mm，需台架测量。',10)
fig.subplots_adjust(left=.135,bottom=.162,right=.959,top=.785,hspace=.29)
fig.savefig(base/'pad.png')
