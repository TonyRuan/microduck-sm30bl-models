"""python compare.py [--font PATH_TO_CHINESE_FONT]. Requires Pillow and NumPy.
Create a two-series plot and event-aligned medians (CSV), from the 1 kHz impact.py results.
"""
import numpy as np, json,csv,argparse
from pathlib import Path
from functools import lru_cache
from PIL import Image, ImageDraw, ImageFont
O=Path(__file__).resolve().parent
parser=argparse.ArgumentParser()
parser.add_argument('--font',type=Path)
a=parser.parse_args()
candidates=['/System/Library/Fonts/STHeiti Medium.ttc','C:/Windows/Fonts/msyh.ttc','/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc']
family=a.font or next((Path(k) for k in candidates if Path(k).is_file()),None)
if family is None:raise RuntimeError('Specify a Chinese font using --font')
x=np.arange(-5,26)
series=[];summaries=[];events_count=[];limit_events=[]
for variant in ['P1','P2']:
 info=json.loads((O/(variant+'_impact.json')).read_text());summaries.append(info)
 trace=np.load(O/(variant+'_impact.npz'))['trace']
 events=list(csv.DictReader((O/(variant+'_landing.csv')).open(encoding='utf-8-sig')))
 events_count.append(len(events));limit_events.append(sum(int(e['sat_ms_15'])>0 for e in events))
 h=np.array([trace[int(e['ms'])+x,int(e['side']=='right')]for e in events])
 T=-np.array([1 if e['side']=='left'else -1 for e in events])[:,None]
 req=T*(h[:,:,0]+h[:,:,1]);vel=-T*h[:,:,3]
 F=h[:,:,6]
 series.append(np.median(np.stack((F,vel,req)),1))
with (O/'median.csv').open('w',encoding='utf-8-sig',newline='')as f:
 w=csv.writer(f)
 w.writerow(['ms','P1_Fz_N','P1_omega_rad_s','P1_requested_Nm','P2_Fz_N','P2_omega_rad_s','P2_requested_Nm'])
 for i,t in enumerate(x):w.writerow([t,*series[0][:,i],*series[1][:,i]])
scale=2
ink='#102F33';most='#087E70';red='#BE4728';muted='#4A6365';grid='#DDE7E2';paper='#F2F6F2'
im=Image.new('RGB',(1640*scale,1060*scale),paper);d=ImageDraw.Draw(im)
@lru_cache(None)
def font(s):return ImageFont.truetype(str(family),size=int(s*scale))
def pt(x,y):return(int(x*scale),int(y*scale))
def text(x,y,t,s=25,c=ink,anchor='lt'):d.text(pt(x,y),t,font=font(s),fill=c,anchor=anchor)
def line(a,b,c=grid,w=1):d.line([pt(*a),pt(*b)],fill=c,width=w*scale)
def rect(a,b,c,r=0):d.rounded_rectangle([pt(*a),pt(*b)],fill=c,radius=r*scale)
text(53,40,'MicroDuck   /   SM30BL      ·      20 s      ·      1 kHz',24,most)
text(48,94,'脚跟触地后，踝舵机的制动负担',51)
for j,(label,c)in enumerate([('P1   上一版',red),('P2   新构型与步态',most)]):
 u=1014+j*258
 line((u,125),(u+54,125),c,6);text(u+72,125,label,27,c,'lm')
L=161;R=1103;W=R-L
def xx(t):return L+(t+5)*W/30
rect((45,201),(1145,942),'white',20)
for i,(title,a,b,ticks) in enumerate([
 ('地面法向力  /  N',0,155,[0,60,120]),
 ('踝角速度  /  rad/s',-1.5,8.5,[0,3,6]),
 ('制动力矩请求  /  N·m',-.2,2.,[0,.5,1,1.5])]):
 top=275+i*215;bottom=top+155
 def yy(v):return bottom-(v-a)*(bottom-top)/(b-a)
 text(78,top-46,title,24)
 rect((xx(0),top),(xx(10),bottom),'#F6F7F1')
 for t in range(-5,26,5):
  line((xx(t),top),(xx(t),bottom),grid if t else '#8AA4A4',1)
  if i==2:text(xx(t),bottom+18,str(t),21,muted,'mt')
 for v in ticks:
  line((L,yy(v)),(R,yy(v)))
  text(L-19,yy(v),str(v),20,muted,'rm')
 for j,col in enumerate([red,most]):
  mid=series[j][i]
  d.line([pt(xx(t),yy(v))for t,v in zip(x,mid)],fill=col,width=4*scale,joint='curve')
  t=int(np.argmax(mid));u=xx(x[t]);v=yy(mid[t])
  d.ellipse((pt(u-5,v-5),pt(u+5,v+5)),fill=col)
  if i==0 and j:text(u-72,v-6,f'{mid[t]:.1f}',21,col,'lb')
  elif i<2:text(u+25,v-5 if not j else v+11,f'{mid[t]:.1f}',21,col,'lb' if not j else 'lt')
 if i==2:
  u=yy(info['cap_Nm'])
  for k in np.arange(L,R,14):line((k,u),(k+6,u),muted,2)
  text(R,u-7,'0.981 N·m 限幅',20,muted,'rb')
 if i==0:
  text(xx(0),top-24,'触地',20,muted,'mt')
  text(xx(5),top-24,'最初 10 ms',20,muted,'mt')
text(629,909,'相对触地时间  /  ms',22,muted,'mt')
rect((1170,201),(1595,942),ink,20)
def get(tag,f):
 return ' → '.join(format(z[tag],f) for z in summaries)
def median(tag,f):
 return get2([z['median_touch'][tag]for z in summaries],f)
def get2(items,f):
 return ' → '.join(format(a,f)for a in items)
metrics=[('触地瞬间向下速度中位数',get2([abs(z['median_touch']['contact_vz_m_s'])for z in summaries],'.3f')+' m/s'),
 ('初触后 15 ms 内踝限幅的比例',' → '.join(str(a)+'/'+str(b)for a,b in zip(limit_events,events_count))),
 ('20 秒内踝限幅总时长',get('ankle_sat_ms','d')+' ms'),
 ('承重时平均滑速',get('instant_slip_mm_s','.2f')+' mm/s')]
for n,(title,val)in enumerate(metrics):
 y=251+n*177
 text(1204,y,title,25,'#DDEDEB');text(1201,y+52,val,34,'#94F3DD')
 if n<3:line((1205,y+137),(1560,y+137),'#386064')
text(50,967,'曲线为各时刻中位数，左右踝统一方向。脚底法向力连续 20 ms 低于 3 N 后首次超过 3 N，计为一次触地。',23,muted)
text(50,1008,'两套构型各用配套步态。平地仿真采用相同接触参数和舵机限幅，实际冲击需通过样机标定。',23,muted)
im.resize((1640,1060),Image.Resampling.LANCZOS).save(O/'impact.png')
