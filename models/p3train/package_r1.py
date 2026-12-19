from pathlib import Path
import zipfile,hashlib,shutil,sys
from markdown_it import MarkdownIt
D=Path(__file__).resolve().parent
R=D.parent/'MicroDuck_P3_Sim_R1';R.mkdir(exist_ok=True)
for name in 'walk hop simulation jump media route observer runs licenses geom'.split():
 p=D/name
 if name=='geom':p=p/'deliver'
 shutil.copytree(p,R/name,dirs_exist_ok=True,ignore=shutil.ignore_patterns('__pycache__','.DS_Store','*.log','*.pyc'))
for name in ['skills.py','demo.py','sequence_test.py','render.py','verify.py','README.md',*D.glob('requirements*.txt')]:
 shutil.copy2(D/name,R)
p=R/'recovery';p.mkdir(exist_ok=True)
files='''README.md basics.py brake.py brace.py blind.py train_brake.py select_brake.py search.py replay.py pilot.py capture.py screen.py terminal.py center.py tune_ff.py transfer.py delay.py validate.py stress.py physical.py test_front.py
back_nominal.json blind.json brace.json brace_train.json catch_seed_back_340_26.json ff_cad.json ff_nominal.json ff_test.json fit.json motion_cad.json physical.json prone_nominal.json recover_back.json recover_ff.json recover_prone.json reflex.json runref457.json seed_back_340_26.json seed_prone_340_26.json stress.json transfer.json
back.npz prone.npz ff.npz full_ff.npz'''.split()
for name in files:shutil.copy2(D/'recovery'/name,p/name)
md=MarkdownIt('commonmark',{'html':False}).enable('table')
pages=[R/'README.md',R/'recovery/README.md',R/'walk/README.md',R/'walk/HOWTO.md',R/'hop/README.md',R/'geom/README.md',R/'geom/recovery_overlap.md',R/'route/README.md',R/'observer/README.md']
for page in pages:
 home=page.parent==R
 html=md.render(page.read_text())
 import re,os
 def maplink(match):
  url=match[1]
  if (page.parent/url).resolve() in pages:return 'href="'+url.removesuffix('.md')+'.html"'
  return match[0]
 html=re.sub('href="([^"]+)"',maplink,html)
 html=html.replace('<table>','<div class="scroll"><table>').replace('</table>','</table></div>')
 heading='<header><span>MICRODUCK &nbsp; / &nbsp; P3 &nbsp; · &nbsp; SM30BL</span><span>训练记录 &nbsp; R1</span></header>'
 if home:
  html=html.replace('<h2>重点结果</h2>', '''<section><figure><video controls preload="metadata" playsinline poster="media/recovery.png" src="media/recovery.mp4"></video><figcaption>01　倒地、爬起与失败对照</figcaption><p>0:00 前倒　11.92 秒开始后倒，23.36 秒开始延迟试验。全程含机械干涉，仅供诊断。</p></figure><figure><video controls preload="metadata" playsinline poster="media/skills.png" src="media/skills.mp4"></video><figcaption>02　步行、小跳与失衡处理</figcaption><p>13 秒开始小跳慢放，随后展示轻微失衡纠偏和严重失衡时的动作锁定。</p></figure></section><h2>重点结果</h2>'''.replace('0:00 前倒','前倒从片头开始，'))
 else:heading+='<nav><a href="../index.html">← 返回动作总览</a></nav>'
 template='''<!doctype html><html lang="zh-CN"><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1"><title>MicroDuck P3 · 运动训练 | R1</title>
 <style>body{background:#f5f6f0;color:#183238;font:16px/1.8 system-ui,"PingFang SC",sans-serif;margin:0}main{width:min(1140px,92%);margin:auto;padding-bottom:96px}header{display:flex;justify-content:space-between;align-items:center;height:74px;border-bottom:2px solid #19383f;letter-spacing:.06em;font-size:14px;font-weight:700;color:#176a62}nav{padding-top:20px}h1{font-size:clamp(32px,4.3vw,52px);line-height:1.24;letter-spacing:-.035em;margin:42px 0 26px}h2{border-top:1px solid #bacac4;padding:21px 0 0;margin:42px 0 13px;font-size:27px}p{margin:13px 0}strong{color:#943923}a{color:#007268;text-decoration-thickness:1px;text-underline-offset:4px}section{display:grid;grid-template-columns:1fr 1fr;gap:22px;margin-top:28px}figure{margin:0;background:#fff;padding-bottom:14px}video{display:block;width:100%;background:#143e45;aspect-ratio:1120/624}figcaption{padding:14px 18px 0;font-size:20px;font-weight:650}figure p{padding:0 18px;margin:6px 0;color:#536460;font-size:15px}.scroll,pre{overflow:auto}table{width:100%;border-collapse:collapse;min-width:660px;font-variant-numeric:tabular-nums}td,th{border-bottom:1px solid #c5d0c9;padding:11px 15px;text-align:left;vertical-align:top}th{background:#123e45;color:white}tr:nth-child(2n){background:#eaf0eb}td:first-child{font-weight:600;min-width:120px}li{margin-bottom:12px}code,pre{background:#e5ede9;padding:3px 5px;border-radius:4px;overflow-wrap:anywhere}pre{padding:18px;background:#153b43;color:#eff9f2}pre code{background:none;padding:0}img{max-width:100%}p,li{overflow-wrap:anywhere}@media(max-width:800px){section{grid-template-columns:1fr}header{font-size:11px}body{font-size:15px}}</style><main>'''
 (R/'index.html' if home else page.with_suffix('.html')).write_text(template+heading+html+'</main></html>')
def allfiles():return sorted(x for x in R.rglob('*') if x.is_file()and x.name!='.DS_Store'and '__pycache__'not in x.parts)
(R/'SHA256SUMS').write_text(''.join(hashlib.sha256(x.read_bytes()).hexdigest()+'  '+str(x.relative_to(R))+'\n'for x in allfiles()if x!=R/'SHA256SUMS'))
out=R.with_suffix('.zip')
with zipfile.ZipFile(out,'w',zipfile.ZIP_DEFLATED,compresslevel=5)as z:
 for x in allfiles():z.write(x,x.relative_to(R.parent))
print(R,len(allfiles()),out.stat().st_size,flush=True)
