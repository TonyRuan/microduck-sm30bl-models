"""Export an axis × posture saturation matrix and time history from analyze.py CSV/NPZ."""
import argparse,json,csv
from pathlib import Path
import numpy as np
from PIL import Image,ImageFont,ImageDraw
from functools import lru_cache
keys=['ff','prone','fb','back','fl','fr','left','right']
labels='前倾 俯卧 后倾 仰卧 左斜 右斜 左侧 右侧'.split()
bg='#f6f7f3';fg='#18383d';tx='#426269';soft='#e3eae7';green='#208575';orange='#bf5034'
fontfiles=['/System/Library/Fonts/STHeiti Light.ttc','/System/Library/Fonts/STHeiti Medium.ttc']
def load(p):return json.loads(p.read_text())
def val(x):
 a=np.clip(x,0,1)
 mat=np.array([[230,238,234],[219,236,224],[243,221,162],[211,115,69],[165,54,41]])
 pts=np.array([0,.03,.15,.3,.55])
 return tuple(int(np.interp(a,pts,t))for t in mat.T)
@lru_cache(None)
def font(size,heavy):
 p=Path(fontfiles[int(heavy)])
 if not p.exists():p=Path('/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc')
 return ImageFont.truetype(str(p),size)
def text(x,y,t,size=25,col=fg,bold=False,an='lm'):
 dr.text((x,y),str(t),font=font(size,bold),anchor=an,fill=col)
def box(x,y,w,h,fill,r=0):
 dr.rounded_rectangle((x,y,x+w-1,y+h-1),radius=r,fill=fill)
def diagram(d,title,stage):
 global dr
 summary=load(d/'summary.json')['nominal'];stats=summary[stage];model=load(d/'model.json')
 rated=model['rated_Nm']
 names={r['axis']:r['axis_cn']for r in csv.DictReader((d/'axes.csv').open(encoding='utf-8-sig')) if r['suite']=='nominal'}
 rows={(r['case'],r['axis']):r for r in csv.DictReader((d/'axes.csv').open(encoding='utf-8-sig')) if r['suite']=='nominal'and r['stage']==stage}
 if len(rows)!=120:return
 series={r['case']:r for r in csv.DictReader((d/'cases.csv').open(encoding='utf-8-sig')) if r['suite']=='nominal'and r['stage']==stage}
 im=Image.new('RGB',(1640,1536),bg);dr=ImageDraw.Draw(im)
 box(0,0,1640,159,fg)
 text(48,39,title+'   /   SM30BL      ·      15 轴    ·    标称起身站稳 '+str(summary['success'])+' / 8',24,'#9ed6ca')
 text(48,102,'起身时，哪些关节最常触限？',46,'white',True)
 text(1576,65,f"{stats['any_sat_pct']:.1f}%",58,'#f5d38c',True,'rm')
 label={'first':'首次尝试','active':'尝试含重试','rise':'恢复全窗'}[stage]; text(1576,120,label+'中至少一轴触限的时间占比',22,'#e6eeeb',an='rm')
 text(51,206,'按姿势分轴统计触限时间占比  ·  %',30,fg,True)
 text(1580,206,'单轴最重连续 1 秒 RMS  ·  N·m',26,fg,True,'rm')
 X=277;stride=94;Y=293;rh=44
 for k,name in enumerate(labels):text(X+k*stride+44,264,name,23,tx,True,'mm')
 text(51,264,'关节',23,tx,True);text(1080,264,'合并',23,tx,True,'mm')
 text(1172,264,'0',20,tx);text(1475,264,f'额定 {rated:.3f}',20,tx,an='rm')
 order=sorted(names,key=lambda n:-stats['by_axis'][n]['pct'])
 for n,axis in enumerate(order):
  y=Y+rh*n;info=stats['by_axis'][axis]
  text(51,y+20,names[axis],24,fg,n<3)
  for k,key in enumerate(keys):
   v=float(rows[key,axis]['sat_percent']);x=X+k*stride
   box(x,y,90,39,val(v/100),4)
   text(x+45,y+20,('0' if v==0 else '<0.1'if v<.05 else f'{v:.1f}'),21,'white'if v>32 else fg,False,'mm')
  text(1080,y+20,f"{info['pct']:.1f}",23,fg,True,'mm')
  box(1171,y+10,303,19,soft,3);v=info['max_rms1_Nm'];scale=min(1,v/rated)
  if scale>0:box(1171,y+10,max(1,round(303*scale)),19,orange if scale>.95 else green,3)
  text(1580,y+20,f'{v:.3f}',22,fg,True,'rm')
 dr.line((1475,290,1475,Y+15*rh-6),fill=tx,width=2)
 y=Y+rh*15+26
 text(51,y,'任一轴触限',24,fg,True)
 for k,key in enumerate(keys):
  text(X+k*stride+44,y,f"{float(series[key]['any_sat_percent']):.1f}",23,fg,True,'mm')
 text(1080,y,f"{stats['any_sat_pct']:.1f}",23,fg,True,'mm')
 text(1580,y,'时间按并集统计',21,tx,False,'rm')
 dr.line((50,y+34,1580,y+34),fill='#bed1ca',width=2)
 y+=71; axis=order[0];i=model['names'].index(axis)
 text(51,y,f"{names[axis]}的触限时序",28,fg,True)
 text(1580,y,'每格 20 ms，深色表示触限时间更长'+(''if stage=='rise'else '，空白为当前窗口结束后的时间'),21,tx,False,'rm')
 traces=np.load(d/'nominal_10ms.npz',allow_pickle=False)
 end=max(9000,max(int(row['duration_ms'])for row in series.values()))
 end=(end+999)//1000*1000
 sx,span=174,1390
 y+=59
 for j in range(0,end//1000+1,1 if end<12000 else 2):text(sx+j*1000*span/end,y-18,str(j)+' s',18,tx,False,'mm')
 for k,key in enumerate(keys):
  yy=y+k*36;text(51,yy+15,labels[k],21,tx)
  s=int(series[key]['duration_ms']);a=traces[key+'_sat10'][:s//10,i]
  assert int(a.sum())==int(rows[key,axis]['sat_ms'])
  for q,count in enumerate(a.reshape(-1,2).sum(1)):
   x=sx+round(q*20*span/end);e=sx+round((q+1)*20*span/end)
   fill=tuple(round(aa+(bb-aa)*int(count)/20) for aa,bb in zip([219,230,226],[176,64,41]))
   box(x,yy,e-x,26,fill)
  dr.line((sx+s*span/end,yy,sx+s*span/end,yy+26),fill=tx,width=2)
 text(51,1461,{'first':'从释放后第 2 秒起，截到首次等待重试、保持或终止前。','active':'从释放后第 2 秒起，含翻身和重试，剔除末尾保持和终止。','rise':'覆盖释放后 2 至 18.5 秒，保留所有终止后输出。'}[stage]+'合并值按实际时长加权，含失败。',22,tx)
 text(51,1502,'触限相对于仿真的动态扭矩上限。右列采用实际输出，不能据此推定真实热余量。',22,tx)
 im.save(d/('torque.png'if stage=='active'else 'torque_'+stage+'.png'),optimize=True)
if __name__=='__main__':
 p=argparse.ArgumentParser();p.add_argument('folder',type=Path);p.add_argument('--title',default='MicroDuck P6H')
 a=p.parse_args()
 for w in ('active','first','rise'):diagram(a.folder,a.title,w)
