"""Look for a left-foot-supported gravity equilibrium in a bounded pose domain."""
import json
from pathlib import Path
import sys
from types import SimpleNamespace

import numpy as np
from scipy.optimize import differential_evolution, minimize
from scipy.spatial import ConvexHull
from scipy.spatial.transform import Rotation

from static_loads import G, OUTPUT, ROOT, contact_patch, load_stl, mass_model

sys.path.insert(0, str(ROOT / 'work/frame'))
from validate import Checker, motion_maps, parts

SIDE = "left"
OPPOSITE = "right"


class PoseModel:
    def __init__(self, layout, servo_mass):
        self.joints = layout["joints"]
        # One root body followed by the body after each revolute joint.
        self.names = [None, *self.joints]
        self.index = {name: i for i, name in enumerate(self.names)}
        self.parent = [-1] + [self.index[j["parent"]] for j in self.joints.values()]
        self.center = np.array([[0, 0, 0]] + [j["center"] for j in self.joints.values()])
        self.axis = np.array([[0, 0, 0]] + [j["axis"] for j in self.joints.values()])
        self.stance = self.index[SIDE + "_ankle"]
        self.swing = self.index[OPPOSITE + "_ankle"]
        foot = load_stl(OUTPUT / "skin" / (OPPOSITE + "_foot.stl"))
        self.swing_vertices = foot.vertices[ConvexHull(foot.vertices).vertices]
        self.boundary = ConvexHull(contact_patch(SIDE)).equations
        defaults = SimpleNamespace(print_density=1.27, payload_g=250., payload_xyz=(-50., 0., 350.))
        items = mass_model(defaults, self.joints, layout["links"], servo_mass)
        moments = np.zeros((len(self.names),3))
        self.masses = np.zeros(len(self.names))
        for item in items:
            i = self.index[item.body]
            self.masses[i] += item.mass_g / 1000
            moments[i] += item.mass_g / 1000 * item.com_mm
        self.neutral_com = moments / self.masses[:, None]
        self.total = self.masses.sum()
        self.subtree_masses = self.masses.copy()
        self.in_stance_chain = [False] * len(self.names)
        i = self.stance
        while i >= 0:
            self.in_stance_chain[i] = True
            i = self.parent[i]
        for i in range(len(self.names)-1,0,-1):
            self.subtree_masses[self.parent[i]] += self.subtree_masses[i]

    def solve(self, angles):
        # angles = (joint count, sample count), result first dimension = samples.
        n = angles.shape[1]
        count = len(self.names)
        R = np.repeat(np.eye(3)[None,None], n * count, axis=0).reshape(n,count,3,3)
        t = np.zeros((n,count,3))
        for i in range(1,count):
            p = self.parent[i]
            rel = Rotation.from_rotvec(np.deg2rad(angles[i-1])[:,None] * self.axis[i]).as_matrix()
            R[:,i] = R[:,p] @ rel
            t[:,i] = t[:,p] + (R[:,p]-R[:,i]) @ self.center[i]
        # Select a base transform that leaves every point of the stance sole fixed.
        rebase = R[:,self.stance].transpose(0,2,1)
        t = np.einsum("nij,nbj->nbi",rebase,t-t[:,self.stance,None,:])
        R = rebase[:,None] @ R
        xyz = np.einsum("nbij,bj->nbi",R,self.neutral_com) + t
        weighted = xyz * self.masses[None,:,None]
        for i in range(count-1,0,-1):
            weighted[:,self.parent[i]] += weighted[:,i]
        com = weighted[:,0] / self.total
        margin = -(com[:,:2] @ self.boundary[:,:2].T + self.boundary[:,2]).max(axis=1)
        z = R[:,self.swing,2,:] @ self.swing_vertices.T + t[:,self.swing,2,None]
        centers = np.einsum("nbij,bj->nbi",R,self.center) + t
        axes = np.einsum("nbij,bj->nbi",R,self.axis)
        # Gravity moment of child subtree and vertical ground reaction at COM projection.
        delta = weighted - centers * self.subtree_masses[None,:,None]
        moment = np.zeros_like(delta)
        moment[:,:,0] = -delta[:,:,1] * G/1000
        moment[:,:,1] = delta[:,:,0] * G/1000
        for i in range(1,count):
            if self.in_stance_chain[i]:
                moment[:,i,0] += (com[:,1]-centers[:,i,1]) * self.total * G/1000
                moment[:,i,1] -= (com[:,0]-centers[:,i,0]) * self.total * G/1000
        torques = -np.einsum("nbi,nbi->nb",moment,axes)[:,1:]
        return com, margin, z.min(axis=1), torques

    def describe(self, q, rated):
        com, margin, z, torques = self.solve(q[:,None])
        return {"mass_kg":round(self.total,5), "com_mm":com[0].round(4).tolist(),
                "sole_margin_mm":round(margin.item(),4),"swing_min_z_mm":round(z.item(),4),
                "joint_Nm":dict(zip(self.names[1:],torques[0].round(5))),
                "max_rated_fraction":round(np.abs(torques[0]).max()/rated,4)}


def main():
    layout = json.loads((OUTPUT/"frame/placement.json").read_text())
    a1, a2 = [PoseModel(layout, w) for w in (96.,102.)]
    # To reduce risk of unintended inter-leg collisions, try both a narrow
    # combined domain and the larger separately scanned single-joint envelope.
    motion_check=json.loads((OUTPUT/"frame/motion-check.json").read_text())
    joint_names = a2.names[1:]
    broad_limit = motion_check['single_joint_symmetric_limit_deg']
    broad_bounds = [(max(-broad_limit,j['original_range_deg'][0]),min(broad_limit,j['original_range_deg'][1])) for j in a2.joints.values()]
    extended_bounds = []
    isolated = motion_check["single_joint_contiguous"]
    for name, (low, high) in zip(joint_names, broad_bounds):
        if name == "left_hip_roll":
            high = min(16,isolated[name]["1"]["last_clear_deg"])
        elif name.endswith(("hip_pitch", "knee", "ankle")) or name in ("head_pitch", "neck_pitch"):
            low = max(-15,isolated[name]["-1"]["last_clear_deg"])
            high = min(15,isolated[name]["1"]["last_clear_deg"])
        extended_bounds.append((low,high))
    narrow_bounds = [motion_check['coupled_limits_deg'][k] for k in joint_names]
    out = []
    assembly_parts = parts(layout["joints"], layout["links"])
    checker = Checker(layout["joints"], assembly_parts)
    for label,bounds in [('coupled',narrow_bounds),('individual',broad_bounds),('extended',extended_bounds)]:
        # Sufficient test criteria for this search. A positively bounded result
        # requires both a valid support polygon and an unloaded swing sole.
        def score(angles):
            q = np.atleast_2d(angles)
            com, margin, z, torque = a1.solve(q)
            rated_fraction = np.max(abs(torque),axis=1)/(8*G/100)
            # Optimise a balanced margin/clearance/torque utility and avoid
            # large motor deflections once the margins are met.
            return (np.maximum(0,3-margin)*4 + np.maximum(0,2-z)*2 +
                    12*np.maximum(0,rated_fraction-.92) + .00001*(q*q).sum(axis=0))

        candidates=[]
        for seed in [47,112]:
            opt=differential_evolution(score,bounds,seed=seed,workers=1,vectorized=True,
                updating="deferred",popsize=9,maxiter=200,tol=.0005,polish=False)
            for q in opt.population[np.argsort(opt.population_energies)[:8]]:
                d1=a1.describe(q,8*G/100)
                d2=a2.describe(q,10*G/100)
                candidates.append((score(q[:,None]).item(),q,d1,d2))
        candidates.sort(key=lambda c:c[0])
        # Refine candidate angles by minimising peak A/1 torque with explicit
        # static support-margin and toe-clearance constraints (epigraph form).
        if label != "coupled":
            def constraints(x):
                _, margin, z, torques = a1.solve(x[:-1, None])
                return np.r_[margin.item()-2, z.item()-2, x[-1]-torques[0], x[-1]+torques[0]]
            opt = minimize(lambda x:x[-1], np.r_[candidates[0][1], 1.0],
                           bounds=list(bounds)+[(0,2)],
                           constraints=[dict(type="ineq",fun=constraints)],method="SLSQP",
                           options=dict(ftol=1e-8,maxiter=300))
            if opt.success:
                q = opt.x[:-1]
                candidates.insert(0,(0.,q,a1.describe(q,8*G/100),a2.describe(q,10*G/100)))
        record = None
        for value, q, d1, d2 in candidates:
            pose = dict(zip(joint_names,q.tolist()))
            acceptable = {v:bool(d["sole_margin_mm"] >= 1 and d["swing_min_z_mm"] >= 1 and
                                    d["max_rated_fraction"] <= 1) for v,d in (("A1_limited",d1),("A2",d2))}
            conflicts = None
            ground_low = None
            path = []
            if any(acceptable.values()):
                conflicts = checker.collisions(pose)
                maps = motion_maps(layout["joints"],pose)
                base = np.linalg.inv(maps[SIDE+"_ankle"])
                lowest = []
                for item in assembly_parts:
                    transform = base @ maps[item["motion"]]
                    minimum = np.min(item["raw"].vertices @ transform[2,:3])+transform[2,3]
                    lowest.append((minimum, item["name"]))
                ground_low = min(lowest)
                if not conflicts and ground_low[0] >= -.001:
                    for fraction in np.linspace(0,1,21):
                        step_pose={j:a*fraction for j,a in pose.items()}
                        step = a2.describe(q*fraction,10*G/100)
                        path.append(dict(fraction=fraction, pairs=checker.collisions(step_pose),
                                         com_support_margin_mm=step["sole_margin_mm"],swing_min_z_mm=step["swing_min_z_mm"]))
            feasible = {v:bool(valid and conflicts == [] and ground_low[0] >= -.001) for v,valid in acceptable.items()}
            entry = dict(domain=label,bounds_deg=dict(zip(joint_names,bounds)),pose_deg=pose,
                         A2=d2,A1_limited=d1,inter_module_pairs=conflicts,
                         all_parts_min_z_mm=(None if ground_low is None else round(ground_low[0],5)),
                         feasible=feasible, path_interpolation_geometry_only=path)
            if record is None or any(feasible.values()):
                record=entry
            if any(feasible.values()):
                break
        out.append(record)
        print(label,record["feasible"],record["A2"]["sole_margin_mm"], record["A2"]["swing_min_z_mm"],
              record["A2"]["max_rated_fraction"],record["A1_limited"]["max_rated_fraction"],flush=True)
    (OUTPUT/"validation/single_support.json").write_text(json.dumps(out,indent=2)+"\n")
    write_report(out)


def write_report(rows):
    lines = [
        "# 左脚单足支撑的计算筛查",
        "",
        "固定左脚的整个足底平面，通过正运动学将全机坐标重定位到该脚。每个姿态计算最终各连杆质心、支撑脚凸包、摆动脚整网格的最低点和全部关节静力矩。只有重心投影落在支撑脚内时，地面压力中心才可位于该投影，竖直反力才能单独平衡整机重量。",
        "",
        "| 搜索范围 | 版本 | 重心到左脚边界 mm | 右脚离地 mm | 峰值静力矩 N·m | 额定占比 | 结果 |",
        "| --- | --- | ---: | ---: | ---: | ---: | --- |"
    ]
    for r in rows:
        for variant, label in (("A2","A/2"),("A1_limited","特别限流版")):
            d = r[variant]
            if d["sole_margin_mm"] < 0:
                load = rate = "—"
            else:
                joint, t=max(d["joint_Nm"].items(),key=lambda x:abs(x[1]))
                load = f"{joint} · {abs(t):.3f}"
                rate = f"{100*d['max_rated_fraction']:.0f}%"
            domain = {"coupled":"髋偏航及横滚 ±2°","individual":"各关节最大 ±10°","extended":"左髋横滚 +16°、选定俯仰轴 ±15°"}[r["domain"]]
            status = "找到静态候选" if r["feasible"][variant] else "搜索未找到合格姿态"
            lines.append(f"| {domain} | {label} | {d['sole_margin_mm']:.1f} | {d['swing_min_z_mm']:.1f} | {load} | {rate} | {status} |")
    lines += [
        "",
        "较小范围沿用整机联合抽样范围。后两组采用各关节逐轴扫描到的范围，并裁剪至上游关节限位。扩展组将左侧髋横滚正向上限放到 16°，两侧髋俯仰、膝、踝与颈部和头部俯仰允许 ±15°，其余仍维持上一组范围。候选的实体间干涉另用 FCL 在该具体组合角度复核。质量、材料、载荷和额定扭矩假设见 [静载筛查](static_loads_zh.md)。",
        "",
        "搜索采用两个固定随机种子的差分进化，每组最多 200 次迭代，在较宽范围再以 SLSQP 最小化限流版的最大关节静力矩。筛选条件为足底余量和摆动脚离地量各至少 1 mm，所有关节低于或等于额定扭矩。搜索结果只覆盖所述假设和尝试范围。",
        "",
        "对合格终点还检查了整机所有模型顶点对地高度，并从零位到终点等比例插值 21 个姿态检查零件干涉。直线插值的前段若摆动脚已经离地而重心仍在另一只脚外，就需要外部支撑。终点可满足静力平衡，仍需独立规划从双足到单足的载荷转移路径，再进行接线、限流、热负荷和防跌落实测。"
    ]
    for r in rows:
        if any(r["feasible"].values()):
            d=r["A2"]
            path=r["path_interpolation_geometry_only"]
            hits=sum(bool(p["pairs"]) for p in path)
            unsupported=sum(p["swing_min_z_mm"]>.1 and p["com_support_margin_mm"]<0 for p in path)
            name = {"individual":"±10°","extended":"扩展角度"}[r["domain"]]
            lines.append(f"在{name}候选的插值中有 {hits} 个姿态报告几何干涉，{unsupported} 个姿态出现右脚离地且重心仍在左脚外。")
    lines += ["","[完整角度、逐轴力矩及插值结果](single_support.json)",""]
    (OUTPUT/"validation/single_support_zh.md").write_text("\n".join(lines))


if __name__=="__main__":
    main()
