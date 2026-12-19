"""Measure shape and overlay the published and new meshes without fitting or stretching."""
import json
from pathlib import Path
import numpy as np
from PIL import Image,ImageDraw,ImageFont
from scipy.ndimage import binary_erosion
from reference import ROOT, OUT, NATIVE, native_items, bounds, mesh_part

VIEW=OUT/'views'
BG=(246,247,243); INK='#233738'; GREEN='#1a685b'; GRAY='#53696b'
def font(size,heavy=False):
    return ImageFont.truetype('/System/Library/Fonts/STHeiti '+('Medium' if heavy else 'Light')+'.ttc',size)
def text(d,p,s,sz,color=INK,b=False):
    d.text(p,s,font=font(sz,b),fill=color)
def bbox_stats(b):
    return np.round(b[1]-b[0],3).tolist()

def projection(items,view,T,lo,hi,pitch=.50):
    nx,ny=(np.ceil((hi-lo)/pitch).astype(int)+4)
    img=Image.new('1',(int(nx),int(ny)))
    draw=ImageDraw.Draw(img)
    for p in items:
        m=mesh_part(p);m.apply_transform(T)
        a=np.rint((m.vertices[:,[view,2]]-lo)/pitch+1).astype(int)
        a[:,1]=ny-1-a[:,1]
        pts=[(int(x),int(y)) for x,y in a]
        for i,j,k in m.faces:draw.polygon([pts[i],pts[j],pts[k]],fill=1)
    return np.asarray(img,dtype=bool)

def overlay(a,b,filename):
    shared=(66,90,90); original=(222,163,82); new=(66,154,149)
    img=np.full((*a.shape,3),BG,dtype=np.uint8)
    img[a&~b]=original; img[b&~a]=new; img[a&b]=shared
    Image.fromarray(img).save(VIEW/filename)
    return dict(reference_only=int((a&~b).sum()),compact_only=int((b&~a).sum()),
                intersection=int((a&b).sum()),union=int((a|b).sum()),
                iou=round(float((a&b).sum()/(a|b).sum()),4))

def render_board(stats):
    canvas=Image.new('RGB',(1380,850),BG);d=ImageDraw.Draw(canvas)
    text(d,(45,30),'MicroDuck  /  三版实际尺寸',38,INK,True)
    text(d,(46,91),'同一厘米标尺  ·  侧视 CAD  ·  脚底对齐',22,GRAY)
    floor=704;pitch=1.1
    for cm in range(0,51,10):
        y=round(floor-10*cm*pitch)
        d.line((92,y,1334,y),fill='#cbd4ce',width=1)
        d.text((78,y),str(cm),font=font(19),fill=GRAY,anchor='rm')
    groups=[('native','官方模型',VIEW/'native_side.png',292),
            ('old','上一版 SM30BL',ROOT/'compact_small/reference/上一版_侧视.png',694),
            ('compact','缩小版 SM30BL',VIEW/'compact_small_side.png',1121)]
    for k,label,file,cx in groups:
        im=Image.open(file).convert('RGBA')
        box=im.getchannel('A').point(lambda a:255 if a>16 else 0).getbbox()
        im=im.crop(box);h=round(stats[k]['XYZ_mm'][2]*pitch)
        im=im.resize((round(h*im.width/im.height),h),Image.Resampling.LANCZOS)
        canvas.paste(im,(cx-im.width//2,floor-h),im)
        d.text((cx,735),label,font=font(25,True),fill=GREEN if k=='compact' else INK,anchor='mt')
        d.text((cx,783),f"{stats[k]['XYZ_mm'][2]/10:.1f} cm",font=font(24),fill=INK,anchor='mt')
    canvas.save(VIEW/'三版实际尺寸.png',optimize=True)

def overlay_board(scores):
    canvas=Image.new('RGB',(1210,820),BG);d=ImageDraw.Draw(canvas)
    text(d,(42,25),'等比放大后的轮廓叠图',34,INK,True)
    text(d,(43,80),'官方零位网格按设计倍率放大，与紧凑版按设计坐标直接叠合。',21,GRAY)
    for idx,(name,label) in enumerate([('side','侧视'),('front','正视')]):
        im=Image.open(VIEW/('outline_'+name+'.png'));im.thumbnail((490,535),Image.Resampling.NEAREST)
        center=300+610*idx
        canvas.paste(im,(center-im.width//2,135))
        text(d,(center-138,691),label+f'    重叠率 {scores[name]["iou"]*100:.1f}%',24,INK,True)
    for x,c,t in [(60,(66,90,90),'重合'),(350,(222,163,82),'仅原版'),(640,(66,154,149),'仅缩小版')]:
        d.rectangle((x,760,x+24,780),fill=c);text(d,(x+40,752),t,21)
    canvas.save(VIEW/'原版轮廓叠图.png',optimize=True)

def main():
    native=native_items(); old=json.loads((ROOT/'compact_small/reference/上一版数字验证.json').read_text())
    compact=json.loads((OUT/'assembly/parts.json').read_text())
    layout=json.loads((OUT/'frame/placement.json').read_text())
    scale=layout['scale']
    T=np.diag([scale,scale,scale,1.]);T[:3,3]=scale*np.asarray(layout['official_trunk_shift_before_scaling'])
    official=bounds(native); comp=bounds(compact)
    head_n=bounds([p for p in native if p['name'].endswith(('top_head_shell','bottom_head_shell'))])
    head_c=bounds([p for p in compact if p['category']=='skin' and p['name'].startswith('head_')])

    stats={'old':dict(XYZ_mm=old['size_xyz_mm'],head_XYZ_mm=old['head_xyz_mm'],head_width_ratio=old['head_width_ratio'])}
    for k,whole,head in [('native',official,head_n),('compact',comp,head_c)]:
        stats[k]=dict(XYZ_mm=bbox_stats(whole),head_XYZ_mm=bbox_stats(head),
                      head_width_ratio=round(float((head[1,1]-head[0,1])/(whole[1,2]-whole[0,2])),5))
    oj={j['joint']:j for j in json.loads((NATIVE/'neutral-geometry.json').read_text())['joints']}
    delta={}
    for name,j in layout['joints'].items():
        a=T@np.r_[oj[name]['position'],1]
        shift=np.array(j['center'])-a[:3]
        delta[name]=dict(reference_point_error_mm=round(float(np.linalg.norm(a[:3]-j['center'])),5),
                         axis_line_offset_mm=round(float(np.linalg.norm(np.cross(shift,j['axis']))),5),
                         direction_error=round(float(np.linalg.norm(np.array(j['axis'])-oj[name]['axis'])),5))
    target=official*scale+T[:3,3]
    scores={}
    for name,view in [('side',0),('front',1)]:
        cols=[view,2]; lo=np.minimum(target[0],comp[0])[cols]-2;hi=np.maximum(target[1],comp[1])[cols]+2
        raw=projection(native,view,T,lo,hi);actual=projection(compact,view,np.eye(4),lo,hi)
        scores[name]=overlay(raw,actual,'outline_'+name+'.png')
    record=dict(measurements=stats,scale=scale,design_foot_origin_offset_mm=T[:3,3].tolist(),
                official_joint_landmarks=delta,projections=scores,pixel_pitch_mm=.50,
                projection_note='Filled orthographic triangles from every modeled part at q=0; intersections divided by unions. Native model includes visible battery and original actuators. Compact measurements include the physical structure, no battery mockup. Uses supplied design transform only; no view-dependent warping.')
    (OUT/'validation/proportions.json').write_text(json.dumps(record,indent=2)+'\n')
    render_board(stats);overlay_board(scores)
    print(stats,scores,flush=True)

if __name__=='__main__':
    main()
