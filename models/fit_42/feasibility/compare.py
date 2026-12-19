"""Collect case outcomes, check the video against the independent 1 ms CAD replay, and export CSV."""
import json,csv,math
from pathlib import Path
D=Path(__file__).resolve().parent
load=lambda f:json.loads((D/f).read_text())
scenarios={
 'nominal':'发布版',
 'hip1':'髋俯仰偏置−1°，踝+1°',
 'hip2':'髋俯仰偏置−2°，踝+2°',
 'knee2':'膝偏置−2°，踝−2°',
 'hipknee1':'髋俯仰和膝偏置各−1°',
 'hipknee2':'髋俯仰和膝偏置各−2°',
 'recalibrated':'重建模型对照',
 'head50':'头部外观件假设减50g',
 'head100':'头部外观件假设减100g',
 'rear50':'后载假设减50g',
 'even100':'头部与后载各假设减50g',
 'printed10':'所有打印件假设减重10%',
 'head_xm10_zm5':'头部后移10mm且下移5mm'}
base,shift=load('drive/head_shift.json')
rebuilt=load('cases/recalibrated.json')
assert base['robot_sha256']==rebuilt['robot_sha256'] and base['cap_percent']==rebuilt['cap_percent']
with (D/'comparison.csv').open('w',encoding='utf-8-sig',newline='') as f:
    writer=csv.writer(f)
    writer.writerow(['名称','分组','质量kg','计时s','结束条件','前进m','侧移m','左膝达限%','右膝达限%','左膝均方根Nm','右膝均方根Nm','颈俯仰均方根Nm','峰值航向绝对偏差°','超出步行角度区间的毫秒采样数','连续交替向前落脚转换数','数据'])
    for k,title in scenarios.items():
        src='drive/head_shift.json' if k==shift['scenario'] else f'cases/{k}.json'
        case=shift if k==shift['scenario'] else load(src)
        assert case['order']==base['order'] and case['policy_sha256']==base['policy_sha256']
        group='原版控制对照' if k=='nominal' or k.startswith(('hip','knee')) else '重建动力学对照'
        r=case['result']
        writer.writerow([title,group,round(case['kg'],4),r['seconds'],r['termination_detail'] or r['reason'],*map(lambda v:round(v,4),r['displacement_m'][:2]),*map(lambda v:round(v,2),case['knees_percent']),*map(lambda v:round(v,4),case['knees_rms']),round(case['rms_Nm'][5],4),round(r['peak_abs_heading_deg'],2),case['beyond_walk_frames'],case['switches'],src])
preview=load('preview.json')
for k in ['nod','bend','combo','deeper','quick']:
    d=load(f'motions/{k}.json')
    assert d['first_fall_s'] is None and d['CAD']['with_overlap']==0 and d['peak_other_body_ground_N']==0
    assert d['CAD']['samples']==round(d['duration_s']/d['dt_s'])+1
    if k in preview:
        assert preview[k]['samples']==d['CAD']['samples']
        assert math.isclose(preview[k]['peak_Nm'],d['max_abs_torque_Nm'],abs_tol=1.e-9)
        assert preview[k]['knees_Nm']==[d['peak_Nm'][i] for i in (3,13)]
    print(k,d['CAD']['samples'],round(d['max_abs_torque_Nm'],4),[round(d['max_q_deg'][i],3) for i in (3,6,7)],d['outside_walk_axes'],round(max(d['max_joint_limit_overshoot_deg'].values()),5),round(d['max_foot_xy_drift_mm'],2),round(d['root_z_dip_mm'],2),round(d['max_tilt_from_reference_deg'],2),round(min(d['min_load_N_after_0p5s']),1))
