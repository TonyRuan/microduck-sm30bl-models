from pathlib import Path
import csv,json,hashlib,numpy as np
D=Path(__file__).resolve().parent
out=D/'run/results'
read=lambda n:json.loads((out/(n+'.json')).read_text())
cases=read('sensitivity')
rows=[('原厚度旧步态',read('stock_previous')),('原厚度新步态',read('stock')),('原厚度九成限幅',read('stock_r90')),('原厚度长测',read('stock_long')),('轻量旧步态',next(d for d in cases if d['case']=='old_nominal')),('轻量新参考',read('nominal')),('轻量新步态',read('walk')),('轻量九成限幅',next(d for d in cases if d['case']=='ppo_r90')),('轻量八成限幅',next(d for d in cases if d['case']=='ppo_r80')),('轻量长测',read('long')),('轻量延迟10ms原参数',next(d for d in cases if d['case']=='ppo_lag10')),('轻量延迟10ms补偿',read('delay'))]
with (out/'summary.csv').open('w',newline='',encoding='utf-8-sig') as f,(out/'motors.csv').open('w',newline='',encoding='utf-8-sig') as g:
 w=csv.writer(f);a=csv.writer(g)
 w.writerow('方案 质量kg 扭矩比例 延迟ms 时长s 前进m 净侧移m 左脚前移 右脚前移 相邻交替 抬脚中位数mm_50Hz 最大倾斜度 最大偏航度 任一轴达限时间占比% 全轴扭矩均方和Nm² 左膝达限% 右膝达限% 左膝RMS_Nm 右膝RMS_Nm 终止 详情'.split())
 a.writerow('方案 关节 达限时间占比% RMS_Nm 最长达限毫秒 峰值Nm 限幅前需求99分位Nm 最高速度rad_s 最小角度deg 最大角度deg'.split())
 for name,r in rows:
    knee=[r['axes'][s+'_knee'] for s in ('left','right')]
    w.writerow([name,round(r['mass_kg'],4),r['ratio'],r['lag_ms'],r['seconds'],round(r['dx_m'],5),round(r['dy_m'],5),*r['forward'],r['alternations'],r['median_lift_mm'],round(r['peak_tilt_deg'],3),round(r['peak_yaw_deg'],3),round(r['any_axis_hit_pct'],3),round(r['sum_square_Nm2'],5),*[round(d[k],5) for k in ('hit_pct','rms_Nm') for d in knee],r['reason'],r['detail']])
    for j,k in r['axes'].items():
        a.writerow([name,j,*[round(k[t],5) for t in ('hit_pct','rms_Nm','max_ms','peak_Nm','pd_p99_Nm','max_speed_rad_s')],*k['q_deg']])
# Check loaded trajectories and sleeve clearances separately from rate-of-effort metrics.
for name,replay in [('stock','stock_replay'),('walk','replay'),('delay','delay_replay')]:
 h=read(name);c=read(name+'_cad');re=read(replay)
 assert hashlib.sha256((out/(name+'.npz')).read_bytes()).hexdigest()==c['trace_sha256']==re['command_sha256']
 assert c['hit_samples']==h['out_of_bounds_ms']==0 and c['samples']==20001
 assert re['max_absolute_tau_error']<1e-9 and re['max_angle_error_rad']<1e-9
 assert re['peak_other_body_ground_N']==0 and re['first_fall_s'] is None and re['alternating_forward_transitions']==sum(re['forward_counts'].values())-1
 with np.load(out/(name+'.npz')) as u:
    vel=u['vel'];tau=u['torque']
    high=((vel*tau>0)&(np.abs(tau)>np.clip(3*.980665*(1-np.abs(vel)/(np.pi/3/.137)),0,.980665)+1e-6))
    print(name,high.sum(),np.abs(vel).max(),re['median_clearance_mm'])
