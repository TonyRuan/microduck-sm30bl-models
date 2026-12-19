from metrics_shell import *
import base64,io
from PIL import Image,ImageDraw
from markdown_it import MarkdownIt
def img(path):
 return 'data:image/'+('png'if path.suffix=='.png'else'jpeg')+';base64,'+base64.b64encode(path.read_bytes()).decode()
def fields():
 # Visible voxel on each 1mm ray. Grey denotes passive full material for all iterations.
 sets=[]
 for stage in ('old','model'):
  for s in 'LR':
   f=np.load((H/'v59' if stage=='old'else D/('C'if s=='L'else 'B'))/f'field{s}.npz')
   x,y,z=f['xyz'].T;y=abs(y)
   frames=f['rho'];assert len(frames)==51
   for u,v,w in ((x,z,y),(x,y,z),(x,y,-z)):
    cols=(u+49).astype(int);rows=((425 if v is z else 85)-v).astype(int)
    assert cols.min()>=0 and cols.max()<205 and rows.min()>=0 and rows.max()<100
    ids=np.full((100,205),-1,int);order=np.argsort(w)
    ids[rows[order],cols[order]]=order
    q=ids[ids>=0]
    raw=np.rint(frames[:,q]*220).astype('uint8');raw[:,f['fixed'][q]]=230
    b=np.full((51,100,205),255,dtype='uint8');b[:,ids>=0]=raw
    plot=Image.fromarray(b.reshape(5100,205),'P')
    pal=np.zeros((256,3),'uint8')
    for j,c in enumerate(([237,245,6],[139,235,78],[58,202,83])):pal[:221,j]=np.interp(np.arange(221),[0,110,220],c)
    pal[230]=[155,170,180];pal[255]=[245,247,245]
    plot.putpalette(pal.ravel().tolist())
    data=io.BytesIO();plot.save(data,format='PNG')
    sets.append('data:image/png;base64,'+base64.b64encode(data.getvalue()).decode())
 return sets
def write():
 d=read(D/'numbers.json');a,b=d.values()
 old=a['old_g']+b['old_g'];new=a['new_g']+b['new_g']
 r=np.sum([a['restored_retained'],b['restored_retained']],axis=0)
 def pct(i,j):return '、'.join([f"{100*(k['solved'][i]['objective']/k['solved'][j]['objective']-1):+.2f}%"for k in (a,b)])
 def obj(i):return ' | '.join([f"{k['solved'][i]['objective']:.5f}" for k in (a,b)])
 mdtext=f'''# MicroDuck SM30BL 头壳复核

**先暂停打印 P6G 左头壳。** 早期减薄误切了左后脑。已做独立修复、重新求解并生成左右壳试算件。P6G 打印包及强化学习模型均未改动。

## 哪些孔限制了上次求解

P6G 的这两件沿用 P6F。上次避开了 P6D 的新孔，但 P6B 自身已经带孔，未能让材料重新进入这些区域。此次沿建模历史向前追溯了三层。

| 来源 | 处理 | 恢复空间 | 最终保留在旧孔内 |
|---|---|---:|---:|
| 早期 SM30BL 适配的 10 条长槽 | 撤销每侧五个切割体 | {r[0,0]/1000:.2f} cm³ | {r[0,1]/1000:.2f} cm³ |
| 官方顶部 13 条窄槽 | 用原壁两侧高度插值补齐 | {r[1,0]/1000:.2f} cm³ | {r[1,1]/1000:.2f} cm³ |
| 官方上喙底板 9 个长孔 | 按实际倾斜壁面恢复 | {r[2,0]/1000:.2f} cm³ | {r[2,1]/1000:.2f} cm³ |
| 左后部意外削穿和薄边 | 左侧按自身外形限制减薄 | {r[3,0]/1000:.2f} cm³ | {r[3,1]/1000:.2f} cm³ |

每排官方孔中各有一个跨中缝，分别按一个计。回填体积及保留量按三维网格差集、交集估算。细槽处按邻近表面近似，局部有极小台阶。未找到用途依据的侧面小孔、螺钉通路和避让区继续保留。将头顶中央大开口、左侧机构口和后部连接口分别补回原型材料会撞偏航驱动板、喙部舵机或横滚活动叉，故这些区域不能随意封住。

## 在同一预算下分开比较

使用原项目六个静载方向、相同安装点和受力节点、1 mm 六面体网格、4.6 mm 滤波半径及 51 轮密度法迭代。两侧分别保持原连续设计的密度积分 44,786 和 48,881 mm³。下表为各工况相对柔度的五次幂平均值开五次方，越小代表同一组载荷下整体变形倾向越低。每一行均从均匀的可设计密度开始重新求解。右壳不需要左后修复。

| 求解起点 | 左 | 右 |
|---|---:|---:|
| 上次的保护范围与底模 | {obj('old')} |
| A　改用局部保护，几何不变 | {obj('A')} |
| U　在 A 基础上恢复手工长槽 | {obj('U')} |
| B　在 U 基础上恢复官方格栅 | {obj('B')} |
| 试算底模　修复左后误切 | {obj('model')} |

按左、右顺序，撤销手工槽这一项使指标变化 {pct('U','A')}，再恢复官方两排格栅使指标变化 {pct('B','U')}。这是给定顺序下的边际差异。右侧细微回升在当前离散模型与有限迭代下没有明确工程意义。此表反映连续材料分配，不可直接当作成品强度或称重。

## 为什么大片区域看起来没变化

上次左右两壳的有效实体单元中，允许改变材料密度的比例分别是 34.42% 和 34.24%。再扣除五个投影面无法触及的区域、接缝及边缘内缩，实际进入开窗候选范围的自由单元仅占各半壳的 24.04% 和 24.12%。旧流程还把同一投影列的最大密度作为参考，去除小窗、窄边以及互相过近的候选。因此有些区域参与过计算，最终也没开窗。比例按 1 mm 体素计，与照片中的表面积及切片填充率无关。

新保护范围保留安装、铰接、接缝、六处载荷和标称触地位附近的材料，缩小了前面板和上喙整块锁定的区域。回填及修复后，自由单元分别占 **48.17% 和 46.93%**。新增加上喙板和斜向投影，禁止窗口切入锁定单元中心。采用滤波后 0.96 阈值提取小于该值的候选，圆整后检查孔边、孔距、装配及实体连通。通过整数规划在冲突的候选之间选择体积削减较大的一组。左后修复区在最后的成形步骤另加避让。

## 左后脑的历史误切

早期代码使用右壳凸包镜像来减薄左壳。两侧安装座不同，导致一处被切穿，邻近点沿 Z 方向仅余约 0.114 mm。试算件用左侧自身轮廓限制该处的切削。以 0.1 mm 步长在 X 从 −35 到 −5 mm、Y 从 3 到 28 mm 的局部范围取 75,551 个点。试算件未见漏空，最小竖直厚度约 1.30 mm。仅反映这一小片区域的竖直扫描，不代表整个头壳的最薄法向壁厚。

## 两半壳试算结果

| 指标 | 左壳 | 右壳 |
|---|---:|---:|
| P6G 同参切片净重 | {a['old_g']:.3f} g | {b['old_g']:.3f} g |
| 试算件同参切片净重 | {a['new_g']:.3f} g | {b['new_g']:.3f} g |
| 新提取的窗口数 | {a['n_windows']} | {b['n_windows']} |
| 新窗之间最小几何间距 | {a['min_gap']:.2f} mm | {b['min_gap']:.2f} mm |
| 复核最低相对刚度 | {a['min_ratio']*100:.1f}% | {b['min_ratio']*100:.1f}% |

两壳合计从 {old:.2f} g 到 {new:.2f} g，净减 {old-new:.2f} g。沿用 PETG、0.4 mm 喷嘴、0.2 mm 层高、两道壁、顶底各三层、12% 填充。以导出的二值装配网格和 P6G 实际网格对照，两个网格步长 1.0 和 0.8 mm、每壳六个工况，表中列出各自 12 组刚度比的最低值。试算件与旧件均采用相同位置的节点施力和固定。试算件装配网格与打印网格配准后的最大顶点偏差小于 0.001 mm。

局部联动复核包括横滚 191 点、下喙 151 点、偏航与横滚 1,443 组，试算件与所查活动邻件未见相交。同一刚体的固定件仍有五组贴合或交叠报告，P6G 同姿态均能复现。左右壳名义最小间距约 0.35 mm。原来的 799 个标称触地采样点全部保留，不能由此推断任意跌倒姿态下的接触力。

**适用范围**　仅供对照及几何试验。已完成局部几何、线弹性静载及软件切片检查。尚未验证真实通风、走线、异物防护、支撑拆除、层间强度或冲击。此次没有更新整机惯量和碰撞体，也没有复跑整机起身与训练。没有证明全局最优。

模型基于 [Pollen Robotics MicroDuck](https://github.com/pollen-robotics/microduck_rl) 改制，修改了 SM30BL 头部安装适配、壳体减薄与开窗。衍生模型采用 [CC BY-NC-SA 4.0](https://creativecommons.org/licenses/by-nc-sa/4.0/)。
'''
 (D/'review.md').write_text(mdtext)
 content=MarkdownIt('commonmark').enable('table').render(mdtext)
 data=[[img(D/f'images/{k}{i}.jpg') for i in range(5)]for k in ['old','blank','test']]
 def inject(title,s):
  nonlocal content
  k='<h2>'+title+'</h2>';assert k in content;content=content.replace(k,k+s)
 inject('哪些孔限制了上次求解','''<nav id="views"></nav><section id="pics">'''+''.join(f'<article><b>{t}</b><img id="im{i}" alt="{t}"></article>'for i,t in enumerate(['P6G 现版','恢复设计空间','试算件']))+'</section>')
 inject('左后脑的历史误切',f'''<img alt="局部竖直厚度" src="{img(D/'rear/crown_trial.png')}">''')
 inject('为什么大片区域看起来没变化','''<nav id="fields"></nav><section id="grids"><article><b>上次求解</b><canvas width="205" height="100"></canvas></article><article><b>本次试算</b><canvas width="205" height="100"></canvas></article></section><nav><label for="step" id="show"></label><input id="step" type="range" min="1" max="51" value="51"></nav><small>每条视线显示最外层的 1 mm 单元。灰蓝为固定区，橙色为低密度，深青为高密度。白色处可能是通孔或视线外区域。第 1 轮显示均匀初始密度。</small>''')
 page='''<!doctype html><html lang="zh-Hans"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>MicroDuck 头壳复核</title><style>*{box-sizing:border-box}body{margin:32px auto;padding:0 4%;max-width:1440px;color:#133f44;font:16px/1.78 system-ui,sans-serif;background:#fbfcf9}h1{font-size:clamp(24px,4vw,38px);line-height:1.3}h2{border-top:2px solid #cfded9;margin-top:32px;padding-top:18px}strong{color:#a34126}small{color:#476468}a{color:#05766d}nav{display:flex;align-items:center;flex-wrap:wrap;gap:8px;margin:14px 0}button{font:inherit;padding:5px 16px;background:#e6efed;border:0;color:#154846;cursor:pointer;border-radius:8px}.on{background:#126256;color:white}section{display:grid;grid-template-columns:repeat(3,1fr);gap:10px}#grids{grid-template-columns:repeat(2,1fr)}article{padding:12px;background:#eff4f1;border-radius:12px}img,canvas{display:block;width:100%;height:auto;max-width:950px;margin:auto}canvas{image-rendering:pixelated}table{display:block;overflow:auto;border-collapse:collapse}th,td{border:1px solid #c2d8d4;padding:.45em 1em;text-align:left}th{background:#163e45;color:white}input{flex:1;accent-color:#05766d}@media(max-width:760px){section,#grids{grid-template-columns:1fr}h2{font-size:21px}article{max-width:500px}button{padding:5px 10px}}</style><body>'''+content+'''<script>
const imgs=@i, panels=@p, el=id=>document.getElementById(id)
function buttons(where,labels,go){
 const items=labels.map((z,n)=>{let b=document.createElement('button');b.textContent=z;el(where).append(b);b.onclick=()=>{items.forEach(x=>x.classList.toggle('on',b===x));go(n)};return b});items[0].click()
}
buttons('views',['右上','正上','底部','左侧','右侧'],n=>imgs.forEach((lst,i)=>el('im'+i).src=lst[n]))
const canv=[...document.querySelectorAll('canvas')], sources=[new Image(),new Image()]
function show(){let t=+el('step').value;el('show').textContent='第 '+t+' / 51 轮';sources.forEach((im,i)=>{if(im.naturalWidth)canv[i].getContext('2d').drawImage(im,0,100*(t-1),205,100,0,0,205,100)})}
el('step').oninput=show;sources.forEach(im=>im.onload=show)
buttons('fields',['左侧','左顶','左底','右侧','右顶','右底'],n=>sources.forEach((im,i)=>im.src=panels[n+6*i]))
</script></body></html>'''
 page=page.replace('@i, panels=',json.dumps(data)+', panels=').replace('@p, el=',json.dumps(fields())+', el=')
 (D/'index.html').write_text(page)
if __name__=='__main__':write()
