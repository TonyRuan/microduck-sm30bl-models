from pathlib import Path
import json,base64
from PIL import Image,ImageDraw,ImageFont
H=Path(__file__).resolve().parent
S=H.parent/'P6D_Skins'
r=json.loads((H.parent/'P6D_FDM/checks/change.json').read_text())
ink='#132f35';sub='#436267';bg='#eef2ef';aqua='#86ded1';primary='#006f67';dark='#093c3c'
fontfile='/System/Library/Fonts/STHeiti Medium.ttc'
im=Image.new('RGB',(3200,2140),'#ffffff');d=ImageDraw.Draw(im)
def text(x,y,s,size,color=ink):
 d.text((x*2,y*2),s,fill=color,font=ImageFont.truetype(fontfile,int(size*2)),anchor='lt')
def box(x,y,w,h,col=bg):
 d.rounded_rectangle([2*x,2*y,2*x+2*w,2*y+2*h],radius=30,fill=col)
def pic(key,x,y,w,h):
 t=Image.open(H/(key+'.png')).convert('RGB')
 f=min(2*w/t.width,2*h/t.height);t=t.resize((round(f*t.width),round(f*t.height)),Image.Resampling.LANCZOS)
 im.paste(t,(int(2*x+w-t.width/2),int(2*y+h-t.height/2)))
def grams(keys):
 return '  →  '.join([f'{sum(r[k][w] for k in keys):.2f}' for w in ['before_g','mass_g']])+' g'
d.rectangle((0,0,3200,320),fill=dark)
text(42,25,'MICRODUCK     /     P6D     +     SM30BL',23,aqua)
text(39,75,'六件外壳轻量化',53,'white')
text(890,35,'新增圆角开窗',21,aqua);text(890,83,'32 处',35,'white')
text(1114,35,'装机净重减少',21,aqua);text(1114,83,'21.72 g',35,'white')
text(1347,35,'六件减重比例',21,aqua);text(1347,83,'9.79%',35,'white')
box(34,190,555,796);pic('stand',43,248,537,716)
text(55,213,'整机站姿',26);text(430,217,'15 个关节',20,sub)
box(612,190,954,419)
for x,key,cap in [(623,'B1','原版   P6B'),(1094,'D1','镂空版   P6D')]:
 text(x+18,213,cap,24,primary if key=='D1' else ink)
 pic(key,x,257,457,307)
text(643,565,'两片头壳各开 7 个窗，保留上喙、螺丝座和接地外缘。',20,sub)
text(1278,563,grams(['head_L','head_R']),20,primary)
for i,(key,cap,keys,tip) in enumerate([('D4','前面板',['face'],'5 窗   ·   保留中央圆环'),('D3','活动下喙',['lower_bill'],'3 窗   ·   保留夹持边'),('D2','左右躯壳',['body_L','body_R'],'10 窗   ·   保留后托连接耳')]):
 x=612+322*i;box(x,631,310,355);text(x+18,651,cap,24);pic(key,x+7,699,296,192)
 text(x+17,902,grams(keys),22,primary)
 text(x+17,947,tip,18,sub)
text(38,1019,'按原 PETG 参数逐件切片估重，未计支撑和外沿。整机为 CAD 站姿示意，图中省略部分线材。',21,sub)
text(1230,1017,'试装版    /    未做实物跌落测试',20,'#aa4816')
im.resize((1600,1070),Image.Resampling.LANCZOS).save(S/'overview.png')
im.resize((880,589),Image.Resampling.LANCZOS).save(H/'small.png')
