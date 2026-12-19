from parts import *
from PIL import Image,ImageDraw,ImageFont
from functools import lru_cache
@lru_cache(None)
def font(x):return ImageFont.truetype('/System/Library/Fonts/STHeiti Medium.ttc',x)
def txt(pt,t,size=24,fill='#173b3f',anchor='lt'):draw.text(pt,t,font=font(size),fill=fill,anchor=anchor)
def tile(x,y,k,xsize=342,ysize=246):
 f=Image.open(D/'gallery'/k)
 f.thumbnail((xsize,ysize),Image.Resampling.LANCZOS);im.paste(f,(x+(xsize-f.width)//2,y+(ysize-f.height)//2))
rs=entries()
weighted=sum(t['delta'] for t in rs if t['base']=='P6F')
mass=sum(t['mass_g'] for t in read(S/'seat.mass.json'))
im=Image.new('RGB',(1640,1100),'#f9faf7');draw=ImageDraw.Draw(im)
ink='#133c40';teal='#006f69';slate='#456266';bg='#edf2ef'
draw.rectangle((0,0,1640,166),fill=ink)
txt((47,30),'MICRODUCK    /    SM30BL    /    P6G',24,'#8cd5c5')
txt((45,80),'整机拓扑优化的取舍',51,'white')
for x,a,b in [(840,'更新种类','14 / 27'),(1090,'装机减重',f'{weighted:.2f} g'),(1368,'整机估重',f'{mass*.001:.3f} kg')]:
 txt((x,39),a,23,'#b0e1d6');txt((x,85),b,38,'white')
for i,k in enumerate(['head_carrier','rear_tray','left_thigh','F01_fixed_saddle']):
 x=44+792*(i%2);y=195+(i//2)*385
 a=next(z for z in rs if z['id']==k)
 draw.rounded_rectangle((x,y,x+757,y+360),radius=22,fill=bg)
 txt((x+26,y+25),a['name'],31,ink);txt((x+733,y+28),f"{a['old']:.2f} → {a['trial']:.2f} g / 件",24,teal,'rt')
 for j in [0,1]:
  tile(x+16+377*j,y+54,k+str(j)+'.jpg',350,247)
  txt((x+193+377*j,y+311),('P6F 原件' if j==0 else 'P6G 优化后'),23,slate if j==0 else teal,'mt')
 draw.line((x+379,y+90,x+379,y+315),fill='#cddbd5',width=2)
txt((50,991),'未采用的 7 种候选',25,teal)
txt((330,991),'活动叉、驱动板、轴承压盖、两根颈杆和两只脚板。六件已优化外壳沿用 P6F。',25,ink)
txt((50,1047),'同参数 PETG 切片净重，不含支撑。F01 每台 15 件。装机估重含 235 g 电池。结果用于局部试装，未经实物强度验证。',22,slate)
im.save(D/'overview.png');im.resize((820,550),Image.Resampling.LANCZOS).save(D/'preview.png')
