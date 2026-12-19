from pathlib import Path
import csv,json,re
O=Path('guide'); P=Path('../MicroDuck_SM30BL_P1')
rows=list(csv.reader((O/'装配顺序.csv').open(encoding='utf-8-sig')))[1:]
s=['# P1 装配分步图', '[总装](README.md) · [视频](assembly.mp4) · [孔位与方向表](装配顺序.csv)', '橙色为正在接合的接口件，绿色为随它一起移动的组件，灰色保持不动。各图取自装入过程中的一个位置。螺钉、样块和柔性线束未画出。']
for a in rows:
 k=a[0];p='step_'+k.zfill(2)+'.png'
 if k=='11':s.append('## 11　补锁前颈梁\n\n沿用第 10 步的姿态，将前颈梁的下端四孔锁入 neck_pitch 的 fixed+。');continue
 s.append('## '+k+'　'+a[1]+' · '+a[-1]+'\n\n![装配步骤 '+k+']('+p+')')
(O/'pictures.md').write_text('\n\n'.join(s)+'\n')
for m in O.glob('*.md'):
 for link in re.findall(r'\]\(([^)]+)\)',m.read_text()):
  if link.startswith('http'):print('remote',link);continue
  val=(P/'guide'/link).resolve() if link.startswith('../') else O/link
  assert val.exists(),(link,val)
print('links ok')
r=json.loads((P/'checks/mass.json').read_text());print([(q['name'],q['mass_g'])for q in r if q['mass_g']>100])
print('assembled files',len(list(O.glob('step*'))))
for k in ('14','23'):
 p=json.load(open('final.json'));print(k,[q['point'] for q in p['bolts'] if str(q['step'])==k])
