"""Compose labeled review views from geometric renders and a machined pin drawing."""
import json
from pathlib import Path
from PIL import Image, ImageDraw, ImageFont
ROOT=Path(__file__).resolve().parents[2]
VIEW=ROOT/'outputs/views'
INK='#1b2930'; MUTED='#57676b'; TEAL='#205c65'; BG='#f4f4ef'
def font(size,bold=False):
    p='/System/Library/Fonts/STHeiti Medium.ttc' if bold else '/System/Library/Fonts/STHeiti Light.ttc'
    return ImageFont.truetype(p,size)
def paste(canvas,path,xy,height):
    a=Image.open(path).convert('RGBA')
    w=round(a.width*height/a.height)
    a=a.resize((w,height),Image.Resampling.LANCZOS)
    canvas.paste(a,xy,a)
    return height/Image.open(path).height
def label(d,xy,s,n,color=INK,b=False):
    d.text(xy,s,fill=color,font=font(n,b))
def main():
    c=Image.new('RGB',(1480,976),BG);d=ImageDraw.Draw(c)
    label(d,(50,35),'MicroDuck  /  SM30BL',43,INK,True)
    label(d,(52,97),'十五轴机械样机     ·     零位装配与单关节分解',24,MUTED)
    d.line((50,150,1430,150),fill='#a5b6b5',width=2)
    # Both panels render the data used for motion and gravity calculations.
    paste(c,VIEW/'assembled.png',(22,166),747)
    label(d,(54,911),'整机高度  715.8 mm',23,TEAL,True)
    d.line((580,183,580,920),fill='#c5ccca',width=2)
    x,y=580,169;h=730
    scale=paste(c,VIEW/'joint_exploded.png',(x,y),h)
    anchors=json.loads((VIEW/'exploded_labels.json').read_text())
    names={'J03':'J03  驱动臂','HORN':'原厂金属舵盘','SM30BL':'SM30BL  舵机',
           'J05':'J05  可拆端板','J01':'J01  固定座','625':'625-2RS  轴承',
           'J06':'J06  轴承压盖','J04':'J04  钢制从动短轴','J02':'J02  活动叉架'}
    for i,(key,name) in enumerate(names.items()):
        ax,ay=anchors[key];ax=x+scale*ax;ay=y+scale*ay
        end_y=196+i*78
        # Small white rim keeps the leader legible against the rendered solid.
        d.line((ax,ay,1130,end_y,1154,end_y),fill='#527074',width=2)
        d.ellipse((ax-4,ay-4,ax+4,ay+4),fill=TEAL,outline=BG,width=1)
        label(d,(1165,end_y-15),name,21)
    label(d,(616,911),'关节分解图中的紧固螺钉已省略',20,MUTED)
    c.save(VIEW/'设计总览.png',optimize=True)

if __name__=='__main__':
    main()
