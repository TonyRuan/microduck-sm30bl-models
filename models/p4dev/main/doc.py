from pathlib import Path
import shutil,hashlib,json,os,re,html,urllib.parse,zipfile
from markdown_it import MarkdownIt
K=Path(__file__).resolve().parents[1]/'MicroDuck_SM30BL_P4'
L=K.with_name('P4_First_Print')
def first():
 for sub in ['guide','print','plates','licenses','battery','gauges']:(L/sub).mkdir(parents=True,exist_ok=True)
 for folder in ['licenses','battery']:shutil.copytree(K/folder,L/folder,dirs_exist_ok=True)
 for pat in ['print/F0*.stl','print/left_shin.stl','print/left_foot.stl','print/trunk.stl','print/rear_tray.stl','plates/00*.3mf','plates/01*.3mf','plates/04*.3mf','gauges/*.stl','guide/installation.png','guide/预装螺母.csv','guide/舵机标定记录.csv']:
  files=list(K.glob(pat));assert files
  for f in files:shutil.copyfile(f,L/f.relative_to(K))
 g=(K/'guide/README.md').read_text().splitlines()
 (L/'guide/README.md').write_text('# 左踝首件与五金\n\n[返回试装顺序](../README.md) · [单轴装入图](module.md)\n\n'+'\n'.join(g[20:35])+'\n\n'+g[37]+'\n')
 (L/'guide/module.md').write_text((K/'guide/module.md').read_text().replace(' · [双髋](hips.md)','').replace('[总装]','[左踝试装]'))
 (L/'README.md').write_text('''# P4 首件包 · SM30BL

**先打 00 盘。** 后续每一项都可单独停下来试装。这个包只用于验证接口、装入与电池空间。所有装机件均与 P4 完整版同版，可复用。

建议 PETG，0.4 mm 喷嘴与线宽，0.20 mm 层高，单位 mm，缩放 100%，保持原朝向，按层打印。整盘约需可用 220 × 220 mm 热床，需预览每层及支撑、外沿和擦嘴禁区。3MF 只含摆放，以下参数由切片器设置。整盘与分件 STL 二选一。

| 顺序 | 只取这些 | 墙数 / 顶底各层 / 网格填充 | 支撑 |
|---|---|---|---|
| 1 | [00 量规三件](plates/00_fit.3mf) | 5 / 4 / 35% | 无 |
| 2 | [01 单轴和左小腿](plates/01_ankle.3mf) | 5 / 4 / 35% | 全域 50°，10 圈附着边 |
| 3 | [左脚掌一件](print/left_foot.stl) | 4 / 4 / 25% | 无 |
| 4 | [两个空样块](battery/gauges/) | 3 / 3 / 15% | 无，开口朝上 |
| 5 | [04 腰梁和空后托](plates/04_core.3mf) | 5 / 4 / 35% | 全域 50°，10 圈附着边 |

[左踝五金与步骤](guide/README.md) · [单轴装入图](guide/module.md) · [电池后托图解](battery/README.md)

- 00 三件共约 11.9 g。量规通过后再打印左踝。舵盘孔距、安装耳、轴承试孔、隔套及旋转间隙以手上实物为准。单轴装配用的反面支撑也要装齐。
- 电池按 40 × 43 × 79 mm，电控按 18 × 42 × 75 mm。先量实物和插头，断电使用样块检查装入、取出、绑带和出线。后托预置四颗 M3 普通六角螺母，正式固定另用四颗 M3×14 低圆头螺钉。此包先验后托内部空间，最终锁到躯壳还需完整版左右外壳。电池与电控的空样块不承担载荷。
- 04 盘已经包含后托，print 与 battery/print 中的后托为同一件。量规与样块均不装机。后续使用整机包时扣除已完成的件，02 盘去掉左脚掌后重新切片。

该版只完成数字验证。未实测电源、跌倒或冲击。仿真扭簧不含实物。基于 [Pollen Robotics MicroDuck](https://github.com/pollen-robotics/microduck_rl) 修改了 SM30BL 双侧支撑、左踝、腰梁和电池后托。模型遵循 [CC BY-NC-SA 4.0](licenses/UPSTREAM_MODELS.md)，代码许可见 [Apache 2.0](licenses/UPSTREAM_APACHE_2_0.txt)。
''')
def htmlpage(p,root):
 src=p.read_text()
 src=re.sub(r'\]\(([^)]+)\.md\)',lambda m:']('+m[1].replace('README','index')+'.html)' if 'licenses/'not in m[1] else m[0],src)
 md=MarkdownIt('commonmark').enable('table');s=md.render(src)
 h=html.escape(src.splitlines()[0].strip('# '));rel=os.path.relpath(root/'index.html',p.parent)
 s=s.replace('<table>','<div class="table"><table>').replace('</table>','</table></div>')
 if p==K/'README.md':
  s=s.replace('<p><img src="media/walk.png" alt="无护杠步行仿真" /></p>','<video preload="metadata" poster="media/walk.png" controls playsinline src="media/walk.mp4"></video>')
  s=s.replace('<p><img src="media/ff.png" alt="带可拆护杠的恢复姿态" /></p>','<video preload="metadata" poster="media/ff.png" controls playsinline src="media/chain.mp4"></video>')
  s=s.replace('<h2>直接看运动</h2>','<div class="numbers"><div>主机估算重量<b>3.394 kg</b></div><div>60 秒前进<b>4.495 m</b></div><div>峰值力矩余量<b>2.0%</b></div></div><h2>直接看运动</h2>')
 style="""*{box-sizing:border-box}html{background:#f0f3ee;color:#183535}body{max-width:1060px;padding:0 5vw 60px;margin:auto;font:16px/1.85 system-ui,-apple-system,PingFang SC,sans-serif}main{background:#fff;padding:3vw 4vw;border-radius:15px}header{font-weight:700;letter-spacing:1.4px;display:flex;justify-content:space-between;padding:24px 0;font-size:13px}h1{font-size:clamp(24px,4.3vw,42px);line-height:1.27;margin:.25em 0 1em}h1+p{background:#fdf2df;padding:18px 22px;border-left:4px solid #bd691e}h2,h3{line-height:1.42;margin:2em 0 .65em}h2{font-size:24px;border-top:1px solid #cfdad8;padding-top:1em}strong{color:#813d19}p,li{overflow-wrap:anywhere}li{margin-bottom:.75em}a{color:#006a60;text-underline-offset:4px}img,video{display:block;max-width:100%;margin:22px auto;border-radius:10px}video{width:100%}.table,pre{overflow:auto;margin:20px 0}table{min-width:100%;border-collapse:collapse;font-size:14px}td,th{border-bottom:1px solid #dfe7e4;padding:9px 12px;text-align:left;min-width:105px}th,pre{background:#113d3e;color:white}tr:nth-child(even),code{background:#f2f6f4}pre{padding:16px}pre code{background:none}.numbers{display:grid;grid-template-columns:repeat(3,1fr);gap:8px}.numbers div{padding:12px;background:#edf6f3;border-radius:10px;font-size:13px}.numbers b{display:block;font-size:clamp(16px,3vw,28px)}@media(max-width:620px){body{padding:0 10px;font-size:15px}main{padding:15px}header{font-size:11px}.numbers div{font-size:11px;padding:8px}}"""
 out=p.with_name('index.html' if p.stem=='README'else p.stem+'.html')
 out.write_text(f'<!doctype html><html lang="zh-Hans"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>{h}</title><style>{style}</style><header><a href="{rel}">MICRODUCK　/　P4</a><span>SM30BL　·　FDM</span></header><main>{s}</main></html>')
def check(root):
 bad=[]
 for p in list(root.rglob('*.html'))+list(root.rglob('*.md')):
  for a in re.findall(r'(?:href|src)="([^"]+)"|\]\(([^)]+)\)',p.read_text()):
   b=urllib.parse.unquote(html.unescape(a[0]or a[1]).split('#')[0])
   if b.startswith(('http','mailto:')):continue
   f=(p.parent/b).resolve()
   if not f.exists() or not f.is_relative_to(root):bad.append((p.relative_to(root).as_posix(),b))
 print(root.name,'broken',len(bad),bad[:6])
 return bad
def docs():
 first()
 for root in [K,L]:
  for p in root.rglob('*.md'):
   if 'licenses' in p.parts or root==K and p.parent==K/'guide':continue
   htmlpage(p,root)
  check(root)
if __name__=='__main__':docs()
