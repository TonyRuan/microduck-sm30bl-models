"""Render the tested subassembly transforms on the actual assembled meshes. No dynamics."""
import numpy as np, mujoco as mj
from pathlib import Path
import json,sys
from functools import lru_cache
from PIL import Image,ImageDraw,ImageFont
import imageio.v2 as io
ROOT=Path(__file__).resolve().parents[1]
D=ROOT/'assembly';T=ROOT/'training'
def read(p):return json.loads(p.read_text())
art=read(D/'parts.json')
port=read(D/'paths.json')
case={r['seq']:r for r in port}
def transform(r,q):
    if not r.get('tilt',False):return np.eye(3),q*np.array(r['d'])/np.linalg.norm(r['d'])
    side=1 if r['seq']==18 else -1
    ang=np.radians(side*min(q*2.5,11))
    a,b=np.cos(ang),np.sin(ang);rot=np.array([[1,0,0],[0,a,-b],[0,b,a]])
    ctr=np.array([4.86,18*side,175.])
    return rot,ctr-rot@ctr+np.array([0.,.12*side*min(q,4.4),-q])
@lru_cache(None)
def font(px):return ImageFont.truetype('/System/Library/Fonts/STHeiti Medium.ttc',px)
cjk={31:'右腿与腰梁',310:'后托架',370:'前脸面板',2:'头部俯仰桥',4:'头部侧倾关节',5:'下喙舵机',6:'头部承架',16:'左髋 · 俯仰连接桥',17:'左髋 · 偏航连接桥',18:'左髋 · 倾斜合拢',19:'左髋与大腿',25:'右髋 · 俯仰连接桥',26:'右髋 · 偏航连接桥',27:'右髋 · 倾斜合拢',28:'右髋与大腿',30:'左髋与腰梁',32:'左侧躯壳',33:'右侧躯壳',35:'右侧头壳',36:'左侧头壳'}
labels={'left_roll_pitch':'左髋俯仰桥','right_roll_pitch':'右髋俯仰桥','left_yaw_roll':'左髋偏航桥','right_yaw_roll':'右髋偏航桥','head_pitch_yaw':'头部俯仰桥','head_yaw_roll':'头部侧倾桥','head_carrier':'头部承架','head_L':'左侧头壳','head_R':'右侧头壳','body_L':'左侧躯壳','body_R':'右侧躯壳','trunk':'腰梁'}
def explanation(i):
    if i in [16,25]:return ['从上方靠近横滚轴。','沿四个接口孔的轴向落座。','先锁紧，再装偏航桥。']
    if i in [17,26]:return ['连接桥从背面滑入。','避开已装好的螺钉头，','待接合面贴平后再锁紧。']
    if i in [18,27]:return ['保留偏航模组的驱动板。','先倾斜 11°，最后 4.4 mm','逐渐回正，贴合后锁紧。']
    if i in [19,28]:return ['髋部组件从前上方靠近。','每向下 2 mm，向后 1 mm。','检查叉架是否顺畅入位。']
    if i==31:return ['托住左腿与腰梁组合。','从右腿的左后上方靠近，','向前、右、下三个方向合入。']
    if i==310:return ['预放四枚 M3 螺母。','先装入模拟配重，再从背后','向前推入，合躯壳后锁紧。']
    if i==370:return ['下喙回零，面板从前方推入。','四孔先锁紧，再试装眼圈、','相机占位片和灯片。']
    if i==30:return ['先接左腿，再接右腿。','从上方斜向送入腰梁，','留出插头和螺钉的空间。']
    if i in [35,36]:return ['先把下喙张开 20°。','先右壳，再左壳。','合壳后再缓慢闭合下喙。']
    if i in [32,33]:return ['外壳从机身侧上方滑入。','注意舵机尾部插头。','先左壳，再右壳。']
    if i==6:return ['先装空的头部承架，','再把下喙舵机装到承架上。','注意插头方向。']
    return ['按照图示方向合拢。','对齐四孔，贴合后锁紧。','遇阻时退回检查。']
def annotate(img,r,p,q):
    i=r['seq'];ink='#203837';teal='#00786c';muted='#536c6a'
    board=Image.new('RGB',(1200,640),'#f3f5ef');board.paste(Image.fromarray(img))
    pen=ImageDraw.Draw(board)
    def word(x,y,s,size,color=ink):pen.text((x,y),s,font=font(size),fill=color,anchor='lt')
    x=855
    word(x,35,'MICRODUCK   /   SM30BL',19,teal)
    word(x,88,'装配步骤   %s'%str(r['step']).zfill(2),24,muted)
    word(x,137,cjk[i],29);pen.line((x,192,1172,192),fill='#aec3ba',width=2)
    for k,txt in enumerate(explanation(i)):word(x,229+k*38,txt,20)
    word(x,373,'移动件',16,muted);word(x,403,r['receiver'],23,teal)
    word(x,463,'剩余行程 q',16,muted);word(x,497,f'{q:.1f} mm' if q>.01 else '已就位',26,teal)
    pen.line((x,552,1160,552),fill='#b7cec5',width=5)
    pen.line((x,552,x+305*p,552),fill=teal,width=5)
    word(x,591,'装配路径演示    /    省略紧固件',16,muted)
    return board
def run(test):
    spec=mj.MjSpec.from_file(str((T/'model/scene.xml').resolve()))
    spec.add_texture(name='sky',type=mj.mjtTexture.mjTEXTURE_SKYBOX,builtin=mj.mjtBuiltin.mjBUILTIN_GRADIENT,width=64,height=192,rgb1=[.143,.22,.235],rgb2=[.43,.53,.53])
    m=spec.compile();m.vis.global_.offwidth=824;m.vis.global_.offheight=640
    m.vis.global_.fovy=32.
    data=mj.MjData(m);opt=mj.MjvOption();opt.geomgroup[:]=0;opt.geomgroup[2]=1;opt.sitegroup[:]=0
    geo=[(m.geom('vis_'+p['name']).id,p['name'].split('__')[0]) for p in art]
    cam=mj.MjvCamera();cam.type=mj.mjtCamera.mjCAMERA_FREE
    m.vis.headlight.ambient[:]=[.42,.42,.42]
    if not test:video=io.get_writer(str(D/'assembly.mp4'),fps=24,codec='libx264',pixelformat='yuv420p',macro_block_size=1,ffmpeg_log_level='error',output_params=['-crf','19','-movflags','+faststart'])
    with mj.Renderer(m,width=824,height=640,max_geom=2200) as ren:
        for i in [16,17,18,19,25,26,27,28,30,31,2,4,6,5,310,32,33,35,36,370]:
            if i not in case or (not case[i].get('tilt') and not case[i].get('d')):continue
            r=case[i];A=r['moving'];B=r['fixed']
            if test and i not in (16,17,18,19,32,35):continue
            mj.mj_resetData(m,data)
            data.qpos[m.joint('mouth').qposadr[0]]=np.radians(r.get('mouth_deg',0.))
            mj.mj_forward(m,data)
            pos=data.geom_xpos.copy();mat=data.geom_xmat.copy()
            moving=[];main=[]
            m.geom_group[:]=5
            for g,k in geo:
                if k not in A and k not in B:continue
                m.geom_group[g]=2
                if k in A:moving.append(g)
                if k==r['receiver']:main.append(g)
                col=([.96,.56,.16] if k==r['receiver'] else [.30,.61,.56]) if k in A else ([.31,.42,.46] if k==r['joint'] else [.55,.64,.66])
                m.geom_rgba[g]=[*col,1]
            dist=min(r['end_mm'],56 if i<30 else 90)
            cam.azimuth={16:124,17:65,18:49,19:239,25:239,26:-65,27:-49,28:118,30:36,31:152,310:51,370:132,32:233,33:123,35:144,36:215,2:110,4:237,6:127,5:211}.get(i,142)
            cam.elevation=-20 if i not in [18,27,6] else -9
            cam.distance=.305 if i in (16,25) else (.38 if i<19 or i in (26,27) else .51)
            if i>=30:cam.distance=.646 if i!=370 else .51
            if i in (4,6,5):cam.distance=.47
            cam.lookat[:]=np.array(r['center'])/1000
            if i in (18,27):cam.lookat[2]-=.036;cam.distance=.477
            if i in (16,25):cam.lookat[2]-=.007
            if i in (19,28):cam.lookat[2]+=.023
            if i in (17,26):cam.lookat[:]+=np.array([-.035,-.013*(1 if i==17 else -1),.024])
            if 32<=i<=36:cam.lookat[1]=np.sign(cam.lookat[1])*.036
            for f in ([32] if test else range(84)):
                u=np.clip((f-7)/58,0.,1.);p=u*u*(3-2*u)
                q=dist*(1-p);rr,t=transform(r,q)
                data.geom_xpos[moving]=pos[moving]@rr.T+t*.001
                data.geom_xmat[moving]=(rr@mat[moving].reshape(-1,3,3)).reshape(-1,9)
                ren.update_scene(data,camera=cam,scene_option=opt)
                scene=ren.scene;scene.flags[mj.mjtRndFlag.mjRND_SHADOW]=0
                img=annotate(ren.render(),r,p,q)
                if f==32:img.save(D/f'step_{str(r["step"]).zfill(2)}.png')
                if not test:video.append_data(np.asarray(img))
    if not test:video.close()
if __name__=='__main__':run('--test' in sys.argv)
