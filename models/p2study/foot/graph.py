"""P1 event-aligned impact diagnostic, generated from the recorded 1ms time series."""
import numpy as np, json,csv
from pathlib import Path
from PIL import Image, ImageDraw, ImageFont
from functools import lru_cache
O=Path(__file__).resolve().parent
info=json.loads((O/'P1_impact.json').read_text())
trace=np.load(O/'P1_impact.npz')['trace']
x=np.arange(-5,26)
events=list(csv.DictReader((O/'P1_landing.csv').open(encoding='utf-8-sig')))
h=np.array([trace[int(e['ms'])+x,int(e['side']=='right')]for e in events])
T=-np.array([1 if e['side']=='left'else -1 for e in events])[:,None]
req=T*(h[:,:,0]+h[:,:,1]);out=T*h[:,:,2];vel=-T*h[:,:,3]
F=h[:,:,6]
for i,t in enumerate(x):
 if -1<=t<=14:print(t,np.round(np.median(np.stack([F[:,i],req[:,i],vel[:,i]]),1),2))
scale=2
ink='#102F33';most='#087E70';red='#BE4728';muted='#4A6365';grid='#DDE7E2';paper='#F2F6F2'
im=Image.new('RGB',(1640*scale,1050*scale),paper);d=ImageDraw.Draw(im)
@lru_cache(None)
def font(s):return ImageFont.truetype('/System/Library/Fonts/STHeiti Medium.ttc',size=int(s*scale))
def pt(x,y):return(int(x*scale),int(y*scale))
def text(x,y,t,s=25,c=ink,anchor='lt'):d.text(pt(x,y),t,font=font(s),fill=c,anchor=anchor)
def line(a,b,c=grid,w=1):d.line([pt(*a),pt(*b)],fill=c,width=w*scale)
def rect(a,b,c,r=0):d.rounded_rectangle([pt(*a),pt(*b)],fill=c,radius=r*scale)
text(53,43,'P1   /   SM30BL     +     20 s    ·    1 kHz',23,most)
text(48,91,'为什么脚一落地，踝舵机就会限幅？',51)
text(1586,96,'904 / 1051 ms',46,red,'rt')
text(1587,153,'两踝占全身限幅时间的 86%',23,muted,'rt')
# stacked time plots with equal widths
L=161;R=1103;W=R-L
def xx(t):return L+(t+5)*W/30
rect((45,212),(1145,942),'white',20)
for i,(title,a,b,ticks,color,array) in enumerate([
 ('地面法向力  /  N',0,170,[0,60,120],ink,F),
 ('踝角速度  /  rad/s',-1.5,8.5,[0,3,6],most,vel),
 ('制动力矩  /  N·m',-.2,2.,[0,.5,1,1.5],red,req)]):
 top=281+i*215;bottom=top+152
 def yy(v):return bottom-(v-a)*(bottom-top)/(b-a)
 text(78,top-44,title,23)
 rect((xx(1),top),(xx(10),bottom),'#FCF1EA')
 for t in range(-5,26,5):
  line((xx(t),top),(xx(t),bottom),grid if t else '#8AA4A4',1)
  if i==2:text(xx(t),bottom+18,str(t),21,muted,'mt')
 for v in ticks:
  line((L,yy(v)),(R,yy(v)))
  text(L-19,yy(v),str(v),20,muted,'rm')
 low,mid,high=np.percentile(array,[10,50,90],axis=0)
 d.polygon([pt(xx(t),yy(y))for t,y in zip(x,high)]+[pt(xx(t),yy(y))for t,y in zip(x[::-1],low[::-1])],fill=['#CFDDDF','#BBE1DA','#F8D0BF'][i])
 d.line([pt(xx(t),yy(v))for t,v in zip(x,mid)],fill=color,width=4*scale,joint='curve')
 if i==2:
  d.line([pt(xx(t),yy(v))for t,v in zip(x,np.median(out,0))],fill=ink,width=3*scale)
  u=yy(.980665)
  for k in np.arange(L,R,14):line((k,u),(k+6,u),muted,2)
  text(R,u-7,'0.981 N·m 限幅',19,muted,'rb')
  text(R-235,top-44,'控制器请求',21,red,'rt');text(R,top-44,'模拟输出',21,ink,'rt')
 if i==0:
  text(xx(0),top-24,'触地',20,muted,'mt')
  text(xx(6),top-24,'限幅窗口  1–10 ms',20,red,'mt')
text(629,909,'相对触地时间  /  ms',22,muted,'mt')
rect((1170,212),(1595,942),ink,20)
for n,(title,a,b)in enumerate([
 ('01    脚跟先接地','初触时压力中心落在踝轴','后方约 21–22 mm。'),
 ('02    足部快速翻转','踝角速度迅速改变方向，','峰值中位数约 6.1 rad/s。'),
 ('03    舵机短时制动','踝限幅共 904 毫秒，','期间舵机始终在制动。')]):
 y=260+n*214
 text(1205,y,title,29,'#92E5D8');text(1205,y+67,a,25,'white');text(1205,y+110,b,25,'white')
 if n<2:line((1205,y+172),(1560,y+172),'#386064')
text(50,960,'110 次触地按时刻对齐，左右踝统一正方向。实线为各时刻中位数，色带为第 10–90 百分位区间。',23,muted)
text(50,1000,'触地定义为单脚法向力连续 20 ms 低于 3 N 后首次超过 3 N。P1 平地步行仿真，接触参数未经实物标定。',23,muted)
im.resize((1640,1050),Image.Resampling.LANCZOS).save(O/'P1_impact.png')
