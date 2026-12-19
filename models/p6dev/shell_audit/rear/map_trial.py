"""Render a quantitative thickness plot from assembly-space mesh rays."""
from audit import *
from PIL import Image,ImageDraw,ImageFont
from functools import lru_cache
R=D.parent
def make():
    samples=[];xs=np.arange(-35.,-4.999,.1);ys=np.arange(28.,2.999,-.1)
    solids=[solid(tr.load(f))for f in (P/'alltop/P6G_Sim/P6/simulation/assets/head_L.stl',R/'trial296/cad/head_L.stl')]
    for o in solids:
        t=np.zeros((len(ys),len(xs)))
        for i,y in enumerate(ys):
            for j,x in enumerate(xs):
                vals=roofvals(o,x,y)
                if len(vals)>=2:t[i,j]=vals[-1]-vals[-2]
        samples.append(t)
    return samples
def fig():
    t=make()
    im=Image.new('RGB',(1720,1140),'#f7f8f3');dr=ImageDraw.Draw(im)
    @lru_cache(None)
    def font(n):return ImageFont.truetype('/System/Library/Fonts/STHeiti Medium.ttc',n)
    def txt(x,y,s,n,c='#143f46',a='lt'):dr.text((x,y),s,font=font(n),fill=c,anchor=a)
    txt(60,48,'左后头壳   /   历史减薄误切复核',52)
    txt(60,135,'装配坐标下的竖直厚度，采样间距 0.1 mm。沿 Z 轴测量，不代表表面法向最小壁厚。',29,'#4d6873')
    colors=['#ffffff','#c85d43','#e7b957','#80bcac','#245e61']
    for k,(c,label) in enumerate(zip(colors,['无材料','< 0.4 mm','0.4–0.8 mm','0.8–1.2 mm','≥ 1.2 mm'])):
        x=[60,305,612,990,1360][k]
        dr.rounded_rectangle((x,208,x+52,240),6,fill=c,outline='#cad3d0',width=1)
        txt(x+66,211,label,26)
    coords=[(-25,12),(-21,21),(-15,9)]
    for i,arr in enumerate(t):
        X=120+i*825;Y=367
        txt(X,293,['P6G 现有左头壳','重新开窗后的左壳试算件'][i],36)
        for k,row in enumerate(arr):
            for j,val in enumerate(row):
                x=X+j*2.2;y=Y+k*2.2
                dr.rectangle((x,y,x+2.2,y+2.2),fill=colors[int(np.searchsorted([1e-5,.4,.8,1.2],val))])
        dr.rectangle((X,Y,X+660,Y+550),outline='#9aa9a2',width=2)
        for x in range(-35,-4,5):
            txt(X+(x+35)*22,Y+566,str(x),23,'#4a676b','mt')
        for y in range(5,26,5):
            txt(X-14,Y+(28-y)*22,str(y),23,'#4a676b','rm')
        txt(X-10,Y,'Y',21,'#4a676b','rm');txt(X+694,Y+566,'X',21,'#4a676b')
        for k,(x,y)in enumerate(coords):
            u=X+(x+35)*22;v=Y+(28-y)*22
            dr.ellipse((u-18,v-18,u+18,v+18),fill='#142f40',outline='white',width=2)
            txt(u,v+1,str(k+1),23,'white','mm')
        for k,(x,y) in enumerate(coords):
            value=float(arr[(28-y)*10,(x+35)*10])
            txt(X+k*232,994,str(k+1)+'  '+(f'{value:.3f} mm'if value else '无材料'),26)
    txt(60,1071,'左图误切源自早期右壳镜像减薄。右图按左壳自身轮廓约束减薄刀体，并在提取开窗时保留修复区。',27,'#4d6873')
    im.save(D/'crown_trial.png')
    print([a.min()for a in t])
if __name__=='__main__':fig()
