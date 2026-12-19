from bundle import D,read,sha
import json,shutil
folder=D/'selected'
out=[]
text='\n## 独立抖动复验\n\n种子 8776–8781 未参与本轮 G7 的选参。每帧从给定整数毫秒范围内均匀抽样。额定限幅不变。\n\n| 逐帧延迟 | 种子 | 时长 s | 结果 | 前进 m | 终点侧移 mm | 限幅时间占比 |\n|---|---|---|---|---|---|---|\n'
for f in ('mild','holdout'):
 a=read(D/f/'report.json')
 for z in a:
  assert z['sha256']['parameters']==sha(folder/'sprint.json')
  status='完成' if z['stop']=='time' else z['stop']
  text+=f"| 0–{-z['lag']} ms | {z['seed']} | {z['sec']:.2f} | {status} | {z['dx']:.3f} | {1000*z['dy']:+.1f} | {z['sat']:.3f}% |\n"
 print(f,'completed',sum(z['stop']=='time'for z in a),'all',sum(z['stop']=='time'and z['dx']>=5.1 and z['sat']<1 for z in a))
 out+=a
(folder/'holdout.json').write_text(json.dumps(out,indent=2)+'\n')
(folder/'README.md').write_text((folder/'README.md').read_text().split('\n## 独立抖动复验')[0]+text+'\n0–10 ms 抖动在独立种子中多次越界，建议仅把这组参数用于仿真对照。\n')
