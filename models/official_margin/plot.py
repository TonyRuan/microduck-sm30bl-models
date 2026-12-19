"""Engineering diagram of parallel vertical reactions, in actual sagittal coordinates."""
from stance import *
from PIL import Image, ImageDraw, ImageFont
from functools import lru_cache
import os
K=2
data=json.loads((D/'stance.json').read_text())
img=Image.new('RGB',(1440*K,825*K),'#F7F8F6');pen=ImageDraw.Draw(img)
ink='#102D35';gray='#456369';mint='#007B70';gold='#BD541E';blue='#2B5E9C';line='#D7E1E0';white='#FFFFFF'
@lru_cache(None)
def font(px,b):
    return ImageFont.truetype(os.getenv('CJK_FONT','/System/Library/Fonts/Hiragino Sans GB.ttc'),px*K,index=2 if b else 0)
def t(x,y,s,px,color=ink,b=0,anchor='mm'):
    pen.text((x*K,y*K),s,fill=color,font=font(px,b),anchor=anchor)
def ln(p,col,w=2):
    pen.line([(round(x*K),round(y*K)) for x,y in p],fill=col,width=round(K*w),joint='curve')
def ring(x,y,r,col,fill=white,w=3):
    pen.ellipse(((x-r)*K,(y-r)*K,(x+r)*K,(y+r)*K),fill=fill,outline=col,width=w*K)
t(43,55,'同样是站立，为什么膝关节负担差这么多？',40,ink,1,'lm')
t(45,112,'左腿侧视图使用相同比例。橙色线段表示膝轴到地面支撑力作用线的力臂。',23,gray,0,'lm')
for i,(key,title,col) in enumerate([('official_mjcf','官方仿真模型',mint),('light','SM30BL 轻量双足',blue),('fit42','SM30BL 带头版',gold)]):
    x=245+i*475
    row=data[key];p=row['legs'][0]
    m=mj.MjModel.from_xml_path(str(D.parent/row['scene']));d=mj.MjData(m)
    mj.mj_resetDataKeyframe(m,d,m.key('STAND' if i==0 else 'stand').id);mj.mj_forward(m,d)
    ground=576; scale=1.78
    origin=d.site('left_foot' if i==0 else 'left_sole').xpos[2]
    knee=d.xanchor[m.joint('left_knee').id]
    lx=x+8
    def mapxz(a):
        return (lx+scale*1000*(a[0]-knee[0]),ground-scale*1000*(a[2]-origin))
    rx=mapxz(d.subtree_com[1])[0]
    pen.rounded_rectangle(((x-217)*K,155*K,(x+217)*K,738*K),radius=17*K,fill=white,outline=line,width=1*K)
    t(x,194,title,26,col,1);t(x,236,f"{row['mass_kg']:.3f} kg    ·    {int(15 if i!=1 else 10)} 轴",21,gray)
    hip,kn,ank=[mapxz(d.xanchor[m.joint('left_'+s).id]) for s in ['hip_pitch','knee','ankle']]
    ln([(x-167,ground),(x+167,ground)],line,3)
    for a in range(ground-5,282,-11):ln([(rx,a),(rx,a-5)],mint,2)
    ln([(rx,ground),(rx,ground-36)],mint,4)
    ln([(rx-8,ground-26),(rx,ground-37),(rx+8,ground-26)],mint,4)
    ln([kn,hip],ink,12);ln([kn,ank],ink,12)
    for (xx,yy),tag in [(hip,'髋'),(ank,'踝')]:
        ring(xx,yy,10,ink,white,4);t(xx+23,yy,tag,19,gray,0,'lm')
    t(kn[0]-23,kn[1],'膝',21,ink,1,'rm')
    yy=kn[1];ln([kn,(rx,yy)],gold,5);ln([(rx,yy-9),(rx,yy+9)],gold,4);ring(*kn,10,gold,white,4)
    t(rx+10,yy,f"{p['projected_arm_mm']:.1f} mm",21,gold,1,'lm')
    t(x,615,'每侧膝关节平均静态扭矩',19,gray)
    t(x,660,f"{row['avg_knee_Nm']:.3f} N·m",33,col,1)
    ln([(x-157,706),(x+157,706)],'#EBF0F1',11)
    ln([(x-157,706),(x-157+314*row['avg_knee_Nm']/data['fit42']['avg_knee_Nm'],706)],col,11)
t(44,782,'按各自站姿和双脚竖直支撑估算，已计入小腿和足部自重。图中数值只表示站立需求，行走时负荷会变化。',21,gray,0,'lm')
img.resize((1440,825),Image.Resampling.LANCZOS).save(D/'knee_load.png')
