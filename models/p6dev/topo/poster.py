from view import *
from PIL import ImageDraw,ImageFont
from functools import lru_cache
ink='#123944';teal='#006d65';light='#eef2ef';bg='#f8f9f6'
N=2
im=Image.new('RGB',(N*1540,N*1020),bg);d=ImageDraw.Draw(im)
@lru_cache(None)
def font(k):return ImageFont.truetype('/System/Library/Fonts/STHeiti Medium.ttc',k*N)
def txt(x,y,label,k=22,c=ink,anchor='lt'):d.text((x*N,y*N),label,font=font(k),fill=c,anchor=anchor)
def panel(x,y,w,h,col='white'):d.rounded_rectangle((x*N,y*N,(x+w)*N,(y+h)*N),16*N,fill=col)
def put(pic,x,y,w,h):
 f=min(w*N/pic.width,h*N/pic.height)
 pic=pic.resize((int(pic.width*f),int(pic.height*f)),Image.Resampling.LANCZOS if f<=1 else Image.Resampling.BILINEAR)
 im.paste(pic,(round((x+w*.5)*N-.5*pic.width),round((y+h*.5)*N-.5*pic.height)))
def cad(n,*params):put(Image.open(art/f'D{n}.png'),*params)
def chartimg(view,iteration):
 m=np.frombuffer(base64.b64decode(view['mask']),np.uint8)
 ids=np.frombuffer(base64.b64decode(view['d']),np.uint8).reshape(-1,view['n'])[iteration]
 vals=np.array([[229,117,57],[241,233,187],[0,111,105]])
 colors=np.zeros((len(m),3),np.uint8)+255;colors[m==2]=[86,99,113]
 colors[m==1]=np.stack([np.interp(ids,[0,125,250],cc)for cc in vals.T],axis=-1).astype('uint8')
 return Image.fromarray(colors.reshape(view['h'],view['w'],3))
wgt=json.loads((root/f'P6{variant}_FDM/checks/change.json').read_text())
old=json.loads((P/'P6D_FDM/checks/change.json').read_text())
mass=sum(v['mass_g'] for v in wgt.values());delta=sum(v['mass_g'] for v in old.values())-mass
sumwin=sum(v['windows'] for v in wgt.values())
d.rectangle([0,0,1540*N,140*N],fill='#123d41')
txt(40,22,'MICRODUCK    /    SM30BL    /    P6'+variant,22,'#95dbcd')
txt(38,65,'从单元密度到打印件',47,'white')
for x,title,digit in [(758,'六件切片净重',f'{mass:.2f} g'),(1040,'比 P6D 减轻',f'{delta:.2f} g'),(1320,'相对原壳新增',f'{sumwin} 个窗')]:
 txt(x,30,title,22,'#93ded2');txt(x,75,digit,35,'white')
txt(40,176,'前面板   /   逐轮求解',29)
for x,c,name in [(692,'#e57539','趋向移除'),(866,'#006f69','趋向保留'),(1046,'#566371','保护区')]:
 d.ellipse((x*N,181*N,(x+19)*N,200*N),fill=c);txt(x+29,180,name,20)
txt(1490,180,'SIMP  ·  9,833 个变量',20,teal,'rt')
v=load('face')['views'][0]
for j,i in enumerate([0,8,189,None]):
 x=34+j*371;panel(x,225,357,237,'white' if i!=None else light)
 if i is not None:put(chartimg(v,i),x+8,277,341,170)
 else:cad(4,x+4,274,349,176)
 txt(x+16,244,('第 '+str(i+1)+' 轮') if i!=None else '阈值提取与圆角处理后',21,teal)
panel(34,491,696,447,light);cad(1,45,552,674,371)
txt(55,512,'头部合装',28)
def num(keys):return ' → '.join(f'{sum(r[k]["mass_g"] for k in keys):.2f}' for r in [old,wgt])+' g'
txt(708,517,num(['head_L','head_R','face','lower_bill']),21,teal,'rt')
for j,(n,label,keys) in enumerate([(3,'下喙',['lower_bill']),(2,'躯壳',['body_L','body_R'])]):
 x=755+j*381;panel(x,491,362,447,light);txt(x+16,512,label,28);txt(x+338,517,str(sum(wgt[k]['windows']for k in keys))+' 个新窗',20,teal,'rt')
 cad(n,x+3,565,356,278)
 txt(x+21,871,num(keys),24,teal)
txt(38,971,'图中重量为 P6D → P6'+variant+'，按同一 PETG 参数逐件切片估算，不含支撑。密度图是优化变量，不能用于判断跌落强度。',21,'#465c60')
im.resize((1540,1020),Image.Resampling.LANCZOS).save(root/f'P6{variant}_Skins/overview.png')
im.resize((878,581),Image.Resampling.LANCZOS).save(art/'overview_sample.png')
