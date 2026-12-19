"""Write the release tables solely from recorded rollouts."""
from pathlib import Path
import csv,json
from collections import Counter
import numpy as np
D=Path(__file__).resolve().parent
def read(path):return json.loads((D/path).read_text())
def paired_csv(rows):
    with (D/'comparison.csv').open('w',encoding='utf-8-sig',newline='')as f:
        out=csv.writer(f)
        out.writerow(['场景','种子','策略','目标时长 s','结束时间 s','结束原因','有效步行','前进 m','终点横移 mm','路径横移绝对均值 mm','交替次数','抬脚中位 mm','最大单轴 RMS Nm','限幅时间 %','偏航峰值 °','最大目标步长 °','总质量 kg','延迟最小 ms','延迟最大 ms'])
        for z in rows:
            out.writerow([z['case'],z['seed'],z['policy'],z['duration_s'],z['seconds'],z['stop'],int(z['walking']),
                z['dx_m'],z['dy_m']*1000,z['mean_abs_dy_m']*1000,z['alternations'],z['median_lift_mm'],
                z['rms_Nm'],z['sat_pct'],z['max_yaw_deg'],z['max_step_deg'],z['mass_kg'],z['lag_min_ms'],z['lag_max_ms']])
def report():
    audit=read('verification.json');rows=read('standards.json')['results'];sensors=read('estimates.json')['results']
    ref,ppo=rows[:2]
    msg=['# P3 平地步行残差 PPO','',
        '本包提供可直接载入的 [模拟策略](policy.py)、[网络权重](weights.npz)、[训练脚本](train.py)和 [50 Hz 步行轨迹](trajectories/nominal.npz)。保留相邻的 `simulation/` 目录。入口为 `walk.policy.Walk(m)`。从稳定站位调用 `reset(d)` 锁定当前朝向，随后每 20 ms 调用一次 `act(d)`，得到 15 个绝对角度目标，单位为弧度。详见[接入、随机化与复现](HOWTO.md)。','',
        f"完成 {audit['total_updates']} 次更新，共 {audit['total_control_frames']:,} 个控制帧。验证选中第 {audit['selected_checkpoint']} 轮，已训练 {audit['selected_control_frames']:,} 帧、{audit['selected_ppo_decisions']:,} 次策略决策。策略每 100 ms 更新两路偏置，基础参考与输出仍以 50 Hz 刷新。零残差对照使用完全相同的 340 ms 反馈步态和额定限幅。此对照只检验这两路学习修正的贡献。",'',
        '## 标称 60 秒与专项测试','',
        f"标称终点横移绝对值由 {abs(ref['dy_m'])*1000:.1f} mm 变为 {abs(ppo['dy_m'])*1000:.1f} mm。前进距离从 {ref['dx_m']:.3f} m 变为 {ppo['dx_m']:.3f} m，限幅时间占比从 {ref['sat_pct']:.3f}% 变为 {ppo['sat_pct']:.3f}%。",'',
        '场景 | 用时 s | 零残差前进 m | PPO 前进 m | 零残差横移 mm | PPO 横移 mm | PPO 交替次数 | PPO 限幅时间占比',
        '---|---:|---:|---:|---:|---:|---:|---:']
    labels=['标称','静置 1.5 s 后接管','固定延迟 5 ms','固定延迟 10 ms','85% 力矩上限','90% 力矩上限和 5 ms','每帧 0–10 ms 延迟']
    for name,a,b in zip(labels,rows[::2],rows[1::2]):
        msg.append(f"{name} | {b['seconds']:.2f} | {a['dx_m']:.3f} | {b['dx_m']:.3f} | {a['dy_m']*1000:+.1f} | {b['dy_m']*1000:+.1f} | {b['alternations']} | {b['sat_pct']:.3f}%")
    msg+=['','## 未见域配对复验','',
        '同一种子下两种策略使用相同的随机化参数和延迟序列。下表中的前进均值包括所有提前停止的测试。有效步行需走满、达到最低前进量且有足够左右交替。','',
        '场景 | 策略 | 走满 | 有效步行 | 全部测试平均前进 m | 平均存活 s','---|---|---:|---:|---:|---:']
    text=[]
    for name,label in [('held','同分布 20 s'),('hard','加严 12 s')]:
        p=read(name+'.json')
        for tag,note in [('zero','零残差'),('ppo','PPO')]:
            g=p[tag]
            runs=read(name+'_'+tag+'.json')['runs']; rows.extend(runs)
            msg.append(f"{label} | {note} | {g['completed']}/{g['n']} | {g['walking']}/{g['n']} | {g['mean_dx_all_m']:.3f} | {g['mean_time_all_s']:.2f}")
        x,y=p['matched_zero'],p['matched_ppo']
        text.append(f"- {label} 有 {p['ppo_only']} 组仅 PPO 有效，{p['zero_only']} 组仅零残差有效。两者同时有效的 {x['n']} 组中，终点横移绝对均值为 {1000*x['mean_abs_dy_walking_m']:.1f} / {1000*y['mean_abs_dy_walking_m']:.1f} mm，限幅时间占比均值为 {x['mean_sat_walking_pct']:.2f}% / {y['mean_sat_walking_pct']:.2f}%（零残差 / PPO）。")
    msg+=['']+text+['','具体失败原因、距离及负载可在[逐次对照表](comparison.csv)中查看。角度越过行走框会终止该场景，不能直接等同于实体摔倒。','',
        '## 估计器依赖与噪声','',
        '策略读取躯干姿态、机体角速度及水平质心位置。横向跟踪和前速估计依赖稳定的局部坐标和位移估计。训练采用模拟真值。以下是选模后单独给读数加误差的测试，物理模型保持标称，接管前静置 1.5 s。一级误差包含 0.035° 姿态白噪声、0.008 rad/s 陀螺仪白噪声、0.25 mm 质心位置白噪声以及零偏和漂移。四倍误差将这些幅度一起放大。完整定义见 [HOWTO.md](HOWTO.md)。','',
        '误差 | 策略 | 10 秒走满 | 平均前进 m | 最大绝对横移 mm','---|---|---:|---:|---:']
    for scale,label in [(0.,'初始航向 +90°、−120°、+179°'),(1.,'一级'),(4.,'四倍')]:
        for k in ('zero','ppo'):
            z=[a for a in sensors if a['scale']==scale and a['policy']==k]
            if z:
                count=sum(a['stop']=='time'for a in z)
                msg.append(f"{label} | {'零残差'if k=='zero'else 'PPO'} | {count}/{len(z)} | {np.mean([a['dx_m']for a in z]):.3f} | {max(a['max_dy_m']for a in z)*1000:.1f}")
    msg+=['','传感器误差检验只统计时间、姿态及角度边界。误差幅度尚未用实际硬件辨识。该包不含实机控制、状态估计器或设备通信代码。','',
           '可核验 [入选权重和模型哈希](selection.json)、[回放误差和种子隔离](verification.json)、[单场景结果](standards.json)、[随机域](held.json)、[加严域](hard.json)及[传感器测试](estimates.json)。']
    failed=[x for x in rows if x['case']=='held' and x['policy']=='ppo' and not x['walking']]
    ankles=sum('ankle' in x['stop'] for x in failed)
    counts=read('diagnose.json')['restored']
    msg+=['','## 失败案例排查','',
        f"同分布试验中，PPO 有 {len(failed)} 组未满足步行条件，其中 {ankles} 组踝关节越出行走姿态框。固定已选权重，在这些场景中每次只将一组物理参数恢复为标称值。恢复电机位置增益与速度阻尼后有 {counts['gains']} 组满足步行条件。只恢复接触参数或时序，分别有 {counts['contact']} 组和 {counts['timing']} 组满足条件。完整结果见[事后排查](diagnose.json)。",
        '',
        '以上特意选取失败场景，不能作为新的成功率估计，也不能单独归因于某个增益。下一步优先核对实际舵机的响应和估计器误差。建议保留零残差反馈步态作为仿真对照。']
    paired_csv(rows)
    (D/'README.md').write_text('\n'.join(msg)+'\n')
if __name__=='__main__':report()
