from pathlib import Path
from hashlib import sha256
import json,shutil,sys
D=Path(__file__).resolve().parent
sim=D.parent/'MicroDuck_SM30BL_P3'/'simulation'
def read(f):return json.loads(f.read_text())
def sha(f):return sha256(f.read_bytes()).hexdigest()
def package(name,archive):
 src=D/f'{name}.json'
 out=D/archive;out.mkdir(exist_ok=True)
 a=read(D/f'p3_{name}'/'report.json')
 assert len(a)>=8
 for z in a:
  assert z['sha256']['parameters']==sha(src)
  assert z['sha256']['model']==sha(sim/'balance.xml')
  assert z['sha256']['controller']==sha(sim/'feedback.py')
  assert z['sha256']['bounds']==sha(sim/'bounds.json')
  assert z['sha256']['verify']==sha(sim/'verify.py')
  assert abs(z['mass']-3.296564538)<1e-9
 assert z['profile']==name
 shutil.copy2(src,out/'sprint.json')
 shutil.copy2(D/'replay_sprint.py',out/'replay_sprint.py')
 shutil.copy2(D/f'p3_{name}'/'report.json',out/'report.json')
 keys='ratio lag seed stop sec dx dy drift yaw forward alternations lift low slip ss fs rms axis sat positive_sat brake_sat requested_peak'.split()
 (out/'summary.tsv').write_text('\t'.join(keys)+'\n'+''.join('\t'.join(str(z[k])for k in keys)+'\n' for z in a))
 text='# P3 快走参考参数\n\n周期 0.320 秒，控制 50 Hz，目标角速率上限 120°/s。使用现有 P3 控制器和姿态边界，额定限幅为每轴 0.980665 N·m。参数由 P2 b10 的步态优化而来，表内结果采用 P3 模型，整机质量 %.6f kg。\n\n'%a[0]['mass']
 text+='| 力矩比例 | 附加延迟 ms | 时间 s | 结果 | 前进 m | 侧移 mm | 有效交替 | 单轴最大 RMS N·m | 限幅时间占比 | 1 kHz 滑速 mm/s |\n|---|---|---|---|---|---|---|---|---|---|\n'
 for z in a:
  lag=str(z['lag']) if z['lag']>=0 else f"0–{-z['lag']}，种子 {z['seed']}"
  status='完成' if z['stop']=='time' else z['stop']
  text+=f"| {z['ratio']:.0%} | {lag} | {z['sec']:.2f} | {status} | {z['dx']:.3f} | {1000*z['dy']:+.1f} | {z['alternations']} | {z['rms']:.3f} | {z['sat']:.3f}% | {z['ss']:.2f} |\n"
 text+='\n限幅时间占比按每毫秒统计任一执行器触及上限的时间。表中接触滑速使用 ss，对每毫秒各承力足（法向载荷超过 3 N）取接触点法向力加权水平速度，再在承力足样本之间取均值。原始记录中的 slip 只在每 20 ms 控制周期的边界采样，固定延迟可能造成明显的相位偏差。fs 对所有接触采样全程按法向力加权。随机延迟每个控制帧取整毫秒均匀分布。表内每个随机工况采用单个种子，选参时也使用了这些种子。不能据此推断硬件成功率或其他随机种子的稳定性。\n\n'
 text+='在该目录执行以下命令，按实际目录修改 simulation 路径。程序读取现有 P3 的 verify.py、feedback.py、bounds.json 和 balance.xml，输出写到 repeat。\n\n```sh\npython replay_sprint.py ../../MicroDuck_SM30BL_P3/simulation --out repeat\n```\n'
 (out/'README.md').write_text(text)
if __name__=='__main__':package(sys.argv[1],sys.argv[2])
