from init import *
import re,zipfile
H=K/'hardware';U=K/'guide'
def setup():
 shutil.copytree(D.parent/'structure/accepted',H,dirs_exist_ok=True)
 copy(H/'膝部侧向送钉.csv',U/'膝部侧向送钉.csv')
 t=table(U/'装配顺序.csv')
 t[0].append('装配视频开始时间')
 times={q[0]:q[-1]for q in table(B1/'guide/装配顺序.csv')[1:]}
 for row in t[1:]:
  row.append(times[row[0]])
  if row[0]=='23':row[6]='第 3、4 孔侧送。P3 的第 4 孔从机体内侧下方向外上方送入，方向 (0, −0.86603, +0.50000)'
 csvfile(U/'装配顺序.csv',t)
 txt=(U/'README.md').read_text().replace('| 23 右 | 向内、向下 | 向外、向上 |','| 23 右 | 向内、向下 | 向外、向上，P3 沿 (0, −0.86603, +0.50000) |')
 (U/'README.md').write_text(txt)
 a=read(H/'assembly.json')['steps']
 csvfile(U/'合拢检查.csv',[table(B2/'hardware/合拢检查.csv')[0]]+[[q[x] for x in ['step','moving_components','fixed_components','already_installed_bolts','end_mm','step_mm','poses','peak_mm3']]+['是'if q['peak_mm3']>1e-4 else '否']for q in a])
 src=D.parent/'quick/selected'
 shutil.copytree(src,K/'quick',dirs_exist_ok=True)
 for file in ['README.md','replay_sprint.py']:
  f=K/'quick'/file;f.write_text(f.read_text().replace('../../MicroDuck_SM30BL_P3/simulation','../simulation').replace('../MicroDuck_SM30BL_P3/simulation','../simulation').replace('F2.json','sprint.json'))
 assert sha(S/'sprint.json')==sha(K/'quick/sprint.json')
 parts=read(E/'mass.json')
 tally=table(B1/'guide/实称记录.csv')
 for row in tally[1:-1]:
  vals=[a['mass_g']for a in parts if a['key']==row[0]];assert vals
  row[2]=round(sum(vals),3)
 tally[-1][2]=round(sum(a['mass_g']for a in parts),3)
 assert abs(sum(t[2]for t in tally[1:-1])-tally[-1][2])<.02
 csvfile(U/'实称记录.csv',tally)
 for k in ['tuned','straight']:
  rows=read(E/('sweep_'+k+'.json'))
  fields='tag seed ratio lag mu tc g vy sec stop dx dy alternations lift ss fs rms p99 sat requested_peak'.split()
  csvfile(E/(k+'.csv'),[['组别','种子','力矩比例','延迟 ms，负号为随机上界','摩擦','足底时间常数 ms','额外 g','横向初速 m/s','运行 s','终止','向前 m','横移 m','交替次数','抬脚中位 mm','负载滑速 mm/s','冲量加权滑速 mm/s','最重单轴 RMS Nm','请求 P99 Nm','整机限幅 %','请求峰值 Nm']]+[[z[f]for f in fields] for z in rows])
 for k in ['i10','i28','i45']:
  if (S/(k+'.json')).exists():(S/(k+'.json')).rename(D/'profiles'/(k+'.json'))
 for k in ['left_foot','right_foot']:
  copy(B2/'hardware'/(k+'.json'),E/'geometry'/(k+'.json'))
def mini():
 mini=D.parent/'P3_左踝首件';mini.mkdir(exist_ok=True)
 for f in ['00_fit.3mf','01_ankle.3mf']:copy(L/f,mini/f)
 copy(P/'left_foot.stl',mini/'02_left_foot.stl')
 for k in ['installation.png','step_13.png','step_20.png']:copy(U/k,mini/k)
 for f in (K/'licenses').iterdir():copy(f,mini/'licenses'/f.name)
 s=(U/'README.md').read_text().split('试装后先拆')[0].split('## 首件从哪里开始')[1]
 s=re.sub(r'\[(.*?)\]\(.*?\)',r'\1',s)
 m=(U/'module.md').read_text()
 m=m[m.index('![空叉'):]
 f=read(E/'slicing/left_foot.json')['total_g']
 g=read(E/'slicing/00_fit.json')['total_g']+read(E/'slicing/01_ankle.json')['total_g']+f
 s=f"""# P3 SM30BL　左踝首件

这份小包可独立使用。须另备舵机和五金。三次分别切片，保留摆位和方向，单位 mm，比例 100%。220 × 220 mm 热床，PETG，0.4 mm 喷嘴与线宽，0.20 mm 层高，顶底各 4 层。3MF 只含几何和排布。按 1.27 g/cm³ 估算含支撑和附着边共约 {g:.1f} g。

| 文件 | 内容 | 网格填充和外壁 | 支撑及附着 |
| --- | --- | --- | --- |
| 00_fit.3mf | 三件量规 | 35%，5 墙 | 关闭 |
| 01_ankle.3mf | 四款 F 件各一，左小腿一件 | 35%，5 墙 | 全域 50°，10 圈 Brim |
| 02_left_foot.stl | 左脚掌，安装平面贴床 | 25%，4 墙 | 关闭 |

量规不装机。合格首件可直接装机。后续打印完整版时跳过 00、01，从 02 中去掉左脚，保留右脚和面板。若实物舵盘孔型或插头不同，先解决接口。先手托、断电试配，检查沉台、孔位、扭转及线束后再考虑带电空载试动。不能直接上跳跃指令。

## 试装
"""+s+"""
![小腿和左踝的相对位置](step_13.png)

![脚底从下方滑入](step_20.png)

## 单轴装入顺序

"""+m+'\n基于 Pollen Robotics MicroDuck 改制，模型按 [CC BY-NC-SA 4.0](licenses/UPSTREAM_MODELS.md) 非商业使用。\n'
 (mini/'先读.md').write_text(s)
 print('starter',g)
if __name__=='__main__':setup();mini()
