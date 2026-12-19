"""Mass-only counterfactuals for the 15-DOF Fit42 and the original deterministic walker."""
import sys, csv, json, tempfile, hashlib
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
import mujoco as mj
D=Path(__file__).resolve().parent; ROOT=D.parent; OUT=D/'evaluation'
sys.path[:0]=[str(ROOT/'official_margin/fit42_recheck'),str(ROOT/'fit_42/training')]
import recheck as audit
import calibrate
from sensitivity import Trial
read=lambda p:json.loads(p.read_text())
def write(p,x):p.write_text(json.dumps(x,indent=2,ensure_ascii=False,allow_nan=False)+'\n')
groups={r['零件名']:r['分类'] for r in csv.DictReader((D/'slice/parts.csv').open(encoding='utf-8-sig'))}
slices=read(D/'slice/unit_mass_g.json')
summary=read(D/'slice/summary.json')
qty=summary['qty']
assert len(groups)==30 and sum(qty.values())==86
base=slices['baseline'];zone=slices['zoned']
# Replace only the six cosmetic pieces; then consider an alternative that leaves the full hips alone.
variants={'baseline':base, 'shell_only':{k:(zone[k] if v=='头壳与前脸' else base[k]) for k,v in groups.items()},
          'mixed':slices['mixed'],'zoned':zone,
          'hips_unchanged':{k:(base[k] if v=='髋桥' else zone[k]) for k,v in groups.items()}}
# Sensitivity target, not a CAD estimate or a preset. Fixed hardware and original hip/foot masses.
target={'通用关节':280.,'头颈内架':93.,'头壳与前脸':122.,'下喙':34.,'腰梁':80.,'髋桥':181.8513,'大腿与小腿':77.,'脚掌':81.8869,'躯壳':42.,'后托':26.}
def total(profile):return sum(qty[k]*v for k,v in profile.items())
def bygroup(profile):
    return {g:sum(v*qty[k] for k,v in profile.items() if groups[k]==g) for g in target}
assert set(groups.values())==set(target)
assert abs(sum(target.values())+summary['nonprint_g']-3200)<1
variants['budget_3200']={k:base[k]*target[g]/bygroup(base)[g] for k,g in groups.items()}
def summarize():
    plan=OUT/'by_group.csv'
    with plan.open('w',encoding='utf-8-sig',newline='') as f:
        w=csv.writer(f);w.writerow(['装机净重g','现在','只改头壳与前脸','仅改填充','分区','分区但保持髋桥','3.2kg设计预算非实测'])
        for g in target:w.writerow([g,*[round(bygroup(v)[g],3) for v in variants.values()]])
        w.writerow(['打印合计',*[round(total(v),3) for v in variants.values()]])
        w.writerow(['其余零件及预留',*[round(summary['nonprint_g'],3)]*len(variants)])
        w.writerow(['整机',*[round(total(v)+summary['nonprint_g'],3) for v in variants.values()]])
    write(OUT/'unit_mass_g.json',variants)
    for name in slices:
        assert abs(total(slices[name])-summary['profiles'][name]['printed_g'])<1.e-6
def export_scene(folder,key):
    # Same collisions as the previous tray recheck; change no visual meshes or other contact pairs.
    robot=ET.parse(folder/'robot.xml');co=robot.find('contact')
    removed=[]
    for p in list(co):
        pair=(p.get('geom1'),p.get('geom2'))
        if pair in audit.PAIRS:co.remove(p);removed.append(pair)
    assert set(removed)==set(audit.PAIRS)
    robot.find('compiler').set('meshdir','../../fit_42/training/model/assets')
    root=ET.parse(folder/'scene.xml').getroot()
    root.remove(root.find('include'))
    for i,x in enumerate(robot.getroot()):root.insert(i,x)
    root.set('model','fit42_mass_'+key)
    path=OUT/f'{key}.xml'
    ET.ElementTree(root).write(path,encoding='utf-8',xml_declaration=True)
    return path
class Walker(Trial):
    _integrate=audit.Probe._integrate
    def __init__(self,path,ratio):
        super().__init__(scene=path,randomize=False,seconds=20.,torque_ratio=ratio)
        self.torque=[];self.positions=[]
def run(key,policy,ratios):
    overrides=variants[key]
    with tempfile.TemporaryDirectory() as tmp:
        folder=Path(tmp)/'model'
        m=calibrate.generate(folder,overrides)
        path=export_scene(folder,key)
        m2=mj.MjModel.from_xml_path(str(path))
        for attr in ['body_mass','body_inertia','body_ipos','key_ctrl','geom_pos','jnt_pos']:
            np.testing.assert_allclose(getattr(m,attr),getattr(m2,attr),atol=1e-12,rtol=1e-10)
        assert m.npair-m2.npair==2
        assert abs(m.body_mass.sum()*1000-summary['nonprint_g']-total(overrides))<1e-4
        conf=read(folder/'parameters.json')
    records=[]
    for ratio in ratios:
        env=Walker(path,ratio)
        assert env.substeps==20 and env.model.npair==1606
        r=audit.measure(env,policy,True,ratio)
        env.close()
        names=conf['joint_order']
        hold=(m.key_ctrl[0]-m.key_qpos[0,m.jnt_qposadr[m.actuator_trnid[:,0]]])*m.actuator_gainprm[:,0]
        r.update(profile=key,com_m=conf['keyframe']['expected_com_world_m'],hold_Nm=dict(zip(names,hold.tolist())),
            print_g=total(overrides),scene_sha256=audit.digest(path))
        tr=r['trial_50Hz']; ax=r['axes_1kHz']
        print(key,ratio,tr['reason'],tr['seconds'],np.round(tr['displacement_m'][:2],3),round(max(v['at_cap_pct'] for v in ax.values()),3),flush=True)
        records.append(r)
    return records
def save_results(records):
    write(OUT/'walk.json',dict(policy_sha256=audit.digest(audit.POLICY),tests=records))
    with (OUT/'walk.csv').open('w',encoding='utf-8-sig',newline='') as f:
        w=csv.writer(f)
        w.writerow('方案 扭矩比例 整机g 站立平均膝扭矩Nm 站立颈扭矩Nm 时长s 前进m 横移m 达限最多轴 达限时间占比% 左膝RMS_Nm 右膝RMS_Nm 颈RMS_Nm 毫秒越界数 左脚前移次数 右脚前移次数 相邻交替次数 结果 详情'.split())
        for r in records:
            tr=r['trial_50Hz'];ax=r['axes_1kHz'];hold=r['hold_Nm']
            hit=max(ax,key=lambda k:ax[k]['at_cap_pct'])
            w.writerow([r['profile'],r['ratio'],round(r['mass_kg']*1000,3),
                round((abs(hold['left_knee'])+abs(hold['right_knee']))/2,5),round(abs(hold['neck_pitch']),5),
                tr['seconds'],*[round(v,5) for v in tr['displacement_m'][:2]],hit,round(ax[hit]['at_cap_pct'],4),
                *[round(ax[k]['rms_Nm'],5) for k in ('left_knee','right_knee','neck_pitch')],r['samples_outside_walk_limits'],
                *tr['forward_landings_by_side'],tr['alternating_adjacent_forward_landings'],tr['reason'],tr['termination_detail']])
if __name__=='__main__':
    OUT.mkdir(exist_ok=True)
    summarize()
    audit.torch.set_num_threads(1)
    assert audit.digest(audit.POLICY)==read(audit.HERE/'trials.json')['policy_sha256']
    policy=audit.PPO.load(audit.POLICY,device='cpu')
    results=[]
    for k in variants: results.extend(run(k,policy,[1.,.95,.90]))
    save_results(results)
