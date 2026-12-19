"""Validate the stored models, test data and PPO snapshots, then export two UTF-8 tables."""
from bench import *
import io
KINDS=('biped','quad')
def read(p):return json.loads(p.read_text())
def report():
    rows=[];rlrows=[];joints=[];summary={}
    for k in KINDS:
        d=ROOT/'results'/k
        m=World(k)
        hold=read(d/'verified_walk.json')
        assert hold['trajectory_sha256']==sha(d/'walk.npz')
        assert hold['max_sampled_qpos_error']<1e-8
        trials={n:read(d/(n+'.json')) for n in TESTS}
        for tag,r in trials.items():
            assert all(sha(ROOT/k/name)==v for name,v in r['files'].items()),(k,tag)
            assert r['config']==asdict(TESTS[tag])
            assert r['ctrl_rate_deg_s']<120.0001 and max(r['peak_Nm'])<=r['cap_Nm']+1.e-7
            assert abs(r['mass_kg']-m.mass-r['config']['extra_g']/1e3)<1e-7
            assert r['reason']!='sim_error'
            rows.append([k,tag,int(r['pass_task']),r['reason'],round(r['seconds'],2),round(r['mass_kg'],4),
                         r['config']['speed'],round(r['along_m'],4),round(r['cross_m'],4),round(r['yaw_deg'],2),
                         round(r['peak_heading_error_deg'],2),round(r['peak_tilt_deg'],2),r['max_rms_axis'],round(r['max_rms_Nm'],4),
                         round(max(r['peak_Nm']),4),r['most_limited_axis'] if r['max_limiting_pct'] else '',round(r['max_limiting_pct'],4),
                         max(r['continuous_cap_ms']),r['outside_walk_samples'],round(max(r['outside_walk_max_deg']),3),
                         '/'.join(map(str,r['forward_swings']))])
        for name in ['walk','turn']:
            v=read(ROOT/'media'/(name+'.json'))['trajectories'][k]
            assert v['model_sha256']==sha(ROOT/k/'scene.xml')
            assert v['trace_sha256']==sha(d/(name+'.npz'))
        for name in ('walk','turn','turn_r','fast','slow','stop','push','push_r','stand'):
            a=trials[name]
            with np.load(d/(name+'.npz')) as f:
                tau=f['applied_ms'].reshape(-1,m.model.nu).astype(float)
                assert np.allclose(np.sqrt((tau*tau).mean(0)),a['rms_Nm'],atol=1e-6)
                assert np.allclose(abs(tau).max(0),a['peak_Nm'],atol=1e-6)
            for i,axis in enumerate(a['order']):
                joints.append([k,name,axis,round(a['rms_Nm'][i],5),round(a['peak_Nm'][i],5),
                               round(a['cap_percent'][i],4),a['continuous_cap_ms'][i],round(a['qspeed_abs_rad_s'][i],4)])
        stats={}
        for key in ['','explore_0.5','explore_1','explore_2','push','start','weak','step','payload']:
            cases=[r for n,r in trials.items() if n.startswith(key)]
            stats[key or 'all']=dict(count=len(cases),task=sum(r['pass_task'] for r in cases),within_box_and_task=sum(r['outside_walk_samples']==0 and r['pass_task'] for r in cases))
        learned=[]
        for seed in (7,31,86):
            folder=ROOT/'runs'/k;doc=read(folder/f'ppo_{seed}.json')
            assert all(sha(ROOT/k/f)==v for f,v in doc['files'].items())
            assert sha(folder/f'ppo_{seed}.zip')==doc['weights']
            if seed==7:stats['pilot_passed']=sum(x['passed'] for x in doc['zero_action'].values())
            for kind,items in [('pilot',doc.get('zero_action',{})),(str(seed),doc['episodes'])]:
                for key,r in items.items():
                    if kind!='pilot':learned.append(r['passed'])
                    rlrows.append([k,kind,key,int(r['passed']),round(r['seconds'],2),int(r['fell']),r['outside_frames'],
                                   round(r['dx_m'],4),round(r['dy_m'],4),round(r['peak_heading_error_deg'],2),
                                   round(r['max_rms_Nm'],4),round(r['max_cap_pct'],4),round(r['action_rms_deg'],4)])
        stats['ppo_passed']=sum(learned);stats['ppo_total']=len(learned)
        summary[k]=stats
    for file,head,data in [
        ('tests','平台 工况 任务通过 结束原因 时长s 总质量kg 目标速度m每秒 沿指令方向位移m 横向累计偏移m 末航向度 峰值航向误差度 最大倾角度 最大RMS轴 最大RMS力矩Nm 全机峰值力矩Nm 达限最多轴 最差轴达限时间百分比 最长连续达限ms 超出步行区采样数 最大超出度 20ms采样迈步次数',rows),
        ('actuators','平台 工况 关节 RMS扭矩Nm 峰值扭矩Nm 达限时间百分比 最长连续达限ms 峰值角速度rad每秒',joints),
        ('policies','平台 种子或基线 评估工况 严格通过 秒 倾倒或碰地 超出步行区帧数 X位移m Y位移m 最大航向误差度 最大RMS力矩Nm 最差轴达限时间百分比 修正角RMS度',rlrows)]:
        assert all(len(head.split())==len(row) for row in data)
        with (ROOT/'results'/(file+'.csv')).open('w',encoding='utf-8-sig',newline='') as f:
            writer=csv.writer(f);writer.writerow(head.split());writer.writerows(data)
    write(ROOT/'results'/'summary.json',summary)
    for k,x in summary.items():print(k,x['all'],x['ppo_passed'],x['pilot_passed'])
if __name__=='__main__':report()
