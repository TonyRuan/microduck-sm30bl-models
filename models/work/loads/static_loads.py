"""Neutral pose, quasi-static gravity and unilateral ground-contact screening."""
import argparse
import csv
import json
from dataclasses import dataclass
from functools import lru_cache
from pathlib import Path

import numpy as np
import trimesh
from scipy.spatial import ConvexHull
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[2]
OUTPUT = ROOT / "outputs"
G = 9.80665


@dataclass
class Item:
    name: str
    body: str | None
    mass_g: float
    com_mm: np.ndarray


@lru_cache
def load_stl(path):
    mesh = trimesh.load_mesh(path, process=True)
    if not mesh.is_volume:
        raise ValueError(f"Invalid volume: {path}")
    return mesh


def world_point(matrix, xyz):
    return (np.asarray(matrix) @ np.r_[xyz, 1.])[:3]


def mass_model(args, joints, links, servo_g):
    parts = json.loads((OUTPUT / "joint/joint_parts.json").read_text())["parts"]
    items = []
    for joint_name, joint in joints.items():
        for part, spec in parts.items():
            mesh = load_stl(OUTPUT / "joint" / (part + ".stl"))
            volume_cm3 = spec['volume_mm3'] / 1000
            assert abs(mesh.volume / 1000 - volume_cm3) < 0.12
            # Internal servo mass distribution is unavailable: approximate its
            # COM at the centre of the 28 x 40 x 37.8 housing.
            local_com = mesh.center_mass
            if part == "REF_SM30BL":
                mass, local_com = servo_g, (0, -10, 18.9)
            elif part == "REF_factory_horn":
                mass = volume_cm3 * 2.70
            elif part == "J04_steel_pin":
                mass = volume_cm3 * 7.85
            elif part == "REF_625_2RS":
                mass = 5.0
            else:
                mass = volume_cm3 * args.print_density
            body = joint["parent"] if spec["group"] == "fixed" else joint_name
            items.append(Item(joint_name + "/" + part, body, mass, world_point(joint["matrix"], local_com)))
        for group, weight, loc, body in [
            ("fixed_fasteners", 14., [0,-18,23], joint["parent"]),
            ("bearing_retainer_2x_M2p5x6", .60, [0,0,-5.5], joint["parent"]),
            ("moving_fasteners", 10., [0,8,20], joint_name),
        ]:
            items.append(Item(joint_name + "/" + group, body, weight, world_point(joint["matrix"], loc)))
    for name, spec in links.items():
        items.append(Item(name, spec["motion"], spec["volume_cm3"] * args.print_density, np.asarray(spec["volume_center"])))
    skin_links = {"trunk_base": None, "bottom_head_shell": "head_roll", "jaw": "mouth",
                  "ankle_left": "left_ankle", "ankle_right": "right_ankle"}
    for part in json.loads((OUTPUT / "skin/parts.json").read_text()):
        mesh = load_stl(OUTPUT / "skin" / (part["part"] + ".stl"))
        items.append(Item(part["part"], skin_links[part["body"]], mesh.volume / 1000 * args.print_density, mesh.center_mass))
    items.append(Item("electronics_and_cable_allowance", None, args.payload_g, np.array(args.payload_xyz)))
    return items


def contact_patch(side):
    mesh = load_stl(OUTPUT / "skin" / (side + "_foot.stl"))
    floor = mesh.vertices[np.isclose(mesh.vertices[:,2], 0, atol=1e-4), :2]
    return floor[ConvexHull(floor).vertices]


def signed_margin(poly, point):
    """Positive inside; outside returns the distance to the nearest boundary."""
    points = np.roll(poly, -1, axis=0) - poly
    t = np.clip(np.einsum("ij,ij->i", point - poly, points) / (points * points).sum(axis=1), 0, 1)
    projection = poly + t[:, None] * points
    distances = np.linalg.norm(projection - point, axis=1)
    best = distances.argmin()
    equations = ConvexHull(poly).equations
    inside = np.max(equations[:, :2] @ point + equations[:,2]) <= 1e-8
    return distances[best] * (1 if inside else -1), (point.copy() if inside else projection[best])


def subtree(items, joints, root):
    members = {root}
    queue = [root]
    while queue:
        current = queue.pop()
        next_children = [j for j,d in joints.items() if d["parent"] == current]
        members.update(next_children)
        queue.extend(next_children)
    return [i for i in items if i.body in members], members


def reactions(case, com, weight, patches):
    if case == "double":
        # One admissible choice for double support. Hold sagittal CoP at COM-x,
        # place the two CoPs at each sole's y centroid, solve force/roll balance.
        coords = {s: np.array([com[0], p[:,1].mean()]) for s,p in patches.items()}
        if any(signed_margin(patches[s], xy)[0] <= 0 for s,xy in coords.items()):
            raise ValueError("Chosen two-foot CoP outside patch; recalculate force distribution")
        f = (com[1] - coords["right"][1]) / (coords["left"][1] - coords["right"][1])
        assert 0 <= f <= 1
        forces = {"left": (coords["left"], weight*f), "right": (coords["right"], weight*(1-f))}
        all_pts = np.vstack(tuple(patches.values()))
        margin, _ = signed_margin(all_pts[ConvexHull(all_pts).vertices], com[:2])
    else:
        side = case.split("_")[-1]
        margin, xy = signed_margin(patches[side], com[:2])
        forces = {side: (xy, weight)}
    return margin, forces


def static_solution(case, items, joints, patches, rated):
    total = sum(i.mass_g for i in items)
    com = sum(i.mass_g * i.com_mm for i in items) / total
    weight = total / 1000 * G
    margin, contacts = reactions(case, com, weight, patches)
    # Vertical force f at (x,y) yields horizontal moment [dy*f,-dx*f,0].
    # Length in metres and mass in kg.
    def moment(xyz, force, axis_center):
        delta = (np.asarray(xyz) - np.asarray(axis_center)) / 1000
        return np.cross(delta, [0., 0., force])
    residual = sum(moment([*xy,0], f, com) for xy,f in contacts.values())
    if case == "double":
        assert np.linalg.norm(residual) < 1e-8
    assert abs(sum(f for xy, f in contacts.values())-weight) < 1e-7
    torque = {}
    virtual_work_errors = []
    for name, joint in joints.items():
        masses, descendants = subtree(items,joints,name)
        net = sum((moment(i.com_mm, -i.mass_g/1000*G, joint["center"]) for i in masses), np.zeros(3))
        for side,(xy,f) in contacts.items():
            if side + "_ankle" in descendants:
                net += moment([*xy,0], f, joint["center"])
        value = -np.dot(net, joint["axis"])
        # Independent centred virtual-work check: take a virtual rotation of
        # this joint and include work by supported feet, even though the
        # physical ground constrains their actual displacement.
        axis = np.asarray(joint["axis"])
        center = np.asarray(joint["center"])
        delta = 1e-5
        points = [i.com_mm for i in masses]
        vertical_forces = [-i.mass_g / 1000 * G for i in masses]
        for side, (xy, force) in contacts.items():
            if side + "_ankle" in descendants:
                points.append([*xy, 0.])
                vertical_forces.append(force)
        rel = np.asarray(points) - center
        z_plus = Rotation.from_rotvec(delta * axis).apply(rel)[:, 2]
        z_minus = Rotation.from_rotvec(-delta * axis).apply(rel)[:, 2]
        hold_by_work = -np.dot(vertical_forces, z_plus - z_minus) / (2000 * delta)
        virtual_work_errors.append(abs(value - hold_by_work))
        torque[name] = {"hold_Nm": round(value, 5), "rated_fraction": round(abs(value)/rated,4)}
    assert max(virtual_work_errors) < 1e-7
    return dict(max_virtual_work_error_Nm=float(max(virtual_work_errors)), total_mass_g=round(total,1), com_mm=np.round(com,3).tolist(),
                support_margin_mm=round(margin,3), trunk_fixture_couple_Nm=np.round(-residual,5).tolist(),
                reaction={s:{"cop_mm":np.round(xy,3).tolist(),"vertical_N":round(f,5)} for s,(xy,f) in contacts.items()},
                joints=torque)



def pitch_sensitivity(items, joints):
    rows = []
    for name in ("neck_pitch", "head_pitch"):
        masses, _ = subtree(items, joints, name)
        weight = sum(i.mass_g for i in masses)
        center = sum(i.mass_g * i.com_mm for i in masses) / weight
        lever_mm = center - joints[name]["center"]
        axis = np.asarray(joints[name]["axis"])
        for degrees in (-5, 0, 5):
            rotation = Rotation.from_rotvec(np.deg2rad(degrees) * axis)
            rotated_lever = rotation.apply(lever_mm) / 1000
            # Negative of the gravitational moment projected on the actuator.
            torque = np.dot(np.cross(rotated_lever, [0, 0, weight * G / 1000]), axis)
            rows.append({"joint": name, "angle_deg": degrees, "hold_Nm": round(torque, 5)})
    return rows


def write_report(results, out):
    a2, a1 = results["A2"], results["A1_limited"]
    density = results["inputs"]["print_density_g_cm3"]
    payload = results["inputs"]["payload_g"]
    xyz = results["inputs"]["payload_xyz_mm"]
    neutral = a2["double"]
    lines = [
        "# SM30BL 机械样机静载筛查",
        "",
        "## 工况与读数",
        "",
        f"在双脚贴平的 CAD 零位，30 kgf·cm 版的估计整机质量为 **{neutral['total_mass_g']/1000:.3f} kg**。重心为 {neutral['com_mm']} mm，地面投影到双脚支撑凸包最近边的距离为 **{neutral['support_margin_mm']:.1f} mm**。世界坐标取 X 向前、Y 向左、Z 向上，原点在地面。",
        "",
        "| 型号与支撑条件 | 质量 kg | 支撑边界余量 mm | 躯干所需额外力偶 N·m | 最大关节静力矩 N·m | 对应额定力矩占比 |",
        "| --- | ---: | ---: | ---: | --- | ---: |",
    ]
    for label, data in (("A/2", a2), ("特别限流版", a1)):
        for case, title in (("double", "双脚"), ("assisted_left", "仅左脚受力"), ("assisted_right", "仅右脚受力")):
            d = data[case]
            joint, load = max(d["joints"].items(), key=lambda pair: pair[1]["rated_fraction"])
            couple = np.linalg.norm(d["trunk_fixture_couple_Nm"])
            lines.append(f"| {label} · {title} | {d['total_mass_g']/1000:.3f} | {d['support_margin_mm']:.1f} | {couple:.3f} | {joint} · {abs(load['hold_Nm']):.3f} | {100*load['rated_fraction']:.0f}% |")
    lines += [
        "",
        "双脚工况采用一组可行的竖直地面反力。左右脚压力中心的 X 坐标都等于整机重心 X，Y 坐标取各自接触凸包顶点的平均 Y，再按力和力矩平衡求两脚分担的载荷。刚性双足的接触力分配并不唯一。脚底接触多边形来自最终脚部 STL 中 Z=0 的顶点，在平整、坚硬地面上取其凸包。",
        "",
        "单脚工况保持同一几何姿态，把对侧脚的载荷设为零。负余量表示重心投影落在该脚外。取支撑脚中最接近重心投影的位置承受全部竖直力，并由躯干上的外部夹具补足表中的力偶，才可形成静力平衡。此工况的髋横滚载荷和力偶用于衡量原地卸载一只脚的代价。迈步需先移动重心，实际步态还会产生惯性力。",
        "",
        "![双脚接触区域、压力中心与重心投影](foot_support.png)",
        "",
        "## 头部俯仰灵敏度",
        "",
        "保持其余关节在零位，每次只改变表中指定的一个关节。表中为该关节的静力矩绝对值，单位 N·m。",
        "",
        "| 关节 | 型号 | −5° | 0° | +5° | 12 V 额定 |",
        "| --- | --- | ---: | ---: | ---: | ---: |"
    ]
    for name in ("neck_pitch", "head_pitch"):
        for label, data, rated in (("A/2",a2,0.980665),("特别限流版",a1,0.784532)):
            rows=[r for r in data["pitch_sensitivity"] if r["joint"]==name]
            values=" | ".join(f"{abs(r['hold_Nm']):.3f}" for r in rows)
            lines.append(f"| {name} | {label} | {values} | {rated:.3f} |")
    lines += [
        "",
        "## 质量模型与计算方法",
        "",
        f"- 打印件使用输出 CAD 的实体体积、最终三角网格和体积中心，按均匀有效密度 {density:g} g/cm³ 估算。此默认值近似实心 PETG。切片填充、壳壁、材料和打印偏差会改变实际质量及重心。",
        f"- 电池、电源、控制器及线束合计假定为 {payload:g} g，集中在躯干 {xyz} mm。此项可替换成实际称重和安装位置。壳体安装件、线束紧固件计入质量预算。",
        "- 每台舵机采用厂家总质量和铝壳主体几何中心估算重心。圆舵盘和钢制从动轴分别按 2.70 和 7.85 g/cm³ 乘 CAD 体积估算。625-2RS 每只假定 5 g。每个关节计固定侧常规紧固件 14 g、J06 压盖的两颗 M2.5×6 沉头螺钉合计 0.60 g，活动侧紧固件 10 g，包含安装耳、端口、圆盘、轴销和叉架螺钉等。紧固件重量分组近似，需以到货五金复核。",
        "- A/2 按每台 102 g、额定 10 kgf·cm，在 12 V 下为 0.981 N·m。旧特别限流版按每台 96 g、额定 8 kgf·cm，为 0.785 N·m。分别采用厂家额定力矩作筛查。100% 代表该静载已用尽额定值。热平衡、实际站立姿态、电源限流、加减速、脚底摩擦和冲击仍需测试。[A/2 厂家规格书](https://www.feetechrc.com/Data/feetechrc/upload/file/20260622/6391773557722774916658958.pdf) · [旧特别限流版规格书](https://www.feetechrc.com/Data/feetechrc/upload/file/20221022/6380202995592078805699797.pdf)",
        "- 对每个关节截取全部子连杆。用各质量的重力、子连杆足底反力对关节轴取矩，取反得到静止时该舵机需给出的有符号扭矩。取 g=9.80665 m/s²。所有关节扭矩还通过小角度中心差分虚功计算交叉核验。本计算覆盖 15 个关节，不涵盖驱动器连续散热、机械强度、插线空间、跌落或闭环行走。",
        "",
        "各工况下每个关节的完整读数见 [joint_gravity.csv](joint_gravity.csv)。[mass_items.csv](mass_items.csv) 给出所有组件的归属、质量与重心，[gravity_results.json](gravity_results.json) 给出分脚载荷、压力中心和外部力偶矢量。用 Python 运行 work/loads/static_loads.py 可重算。参数 --payload-g、--payload-xyz 与 --print-density 可分别修改载荷质量、安装位置与打印件有效密度。",
        ""
    ]
    (out / "static_loads_zh.md").write_text("\n".join(lines))



def plot_support(result, patches, out):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib import font_manager

    # Select a CJK font when present. The geometry and symbols are usable with
    # the English fallback on machines without a CJK system font.
    fonts = {f.name for f in font_manager.fontManager.ttflist}
    family = next((f for f in ("Hiragino Sans GB","Noto Sans CJK SC","Microsoft YaHei") if f in fonts),None)
    if family:
        plt.rcParams["font.family"] = [family, "DejaVu Sans"]
    both = result["A2"]["double"]
    com = np.array(both["com_mm"][:2])
    fig, ax = plt.subplots(figsize=(6.0,6.0), layout="constrained")
    colors = {"left":"#338e93","right":"#567fa9"}
    pts = np.vstack(tuple(patches.values()))
    combined = pts[ConvexHull(pts).vertices]
    ax.fill(*combined.T, color="#f2f3ed")
    closed = np.vstack((combined,combined[0]))
    ax.plot(*closed.T,"--",linewidth=1.3,color="#607064",label="双足支撑边界" if family else "Double-support boundary")
    for side, poly in patches.items():
        label = {"left":"左脚","right":"右脚"}[side] if family else side.capitalize()
        ax.fill(*poly.T,color=colors[side],alpha=.25)
        closed=np.vstack((poly,poly[0]))
        ax.plot(*closed.T,color=colors[side],linewidth=1.8)
        ax.text(*np.mean(poly,axis=0),label,ha="center",va="center",color=colors[side],weight="bold")
        x,y=both["reaction"][side]["cop_mm"]
        ax.plot(x,y,marker="s",color="#202f35",markersize=5,label=("双脚受力时的压力中心" if family else "Double-support CoP") if side=="left" else None)
        edge=result["A2"]["assisted_"+side]["reaction"][side]["cop_mm"]
        ax.plot([com[0],edge[0]],[com[1],edge[1]],":",color="#b35b36",linewidth=1.4)
    ax.plot(*com,marker="*",color="#9d3b19",markersize=13,label="整机重心投影" if family else "Projected centre of mass")
    ax.set_aspect("equal")
    ax.set_xlabel("X 向前 (mm)" if family else "X forward (mm)")
    ax.set_ylabel("Y 向左 (mm)" if family else "Y left (mm)")
    ax.grid(True,color="#dce0dd",linewidth=.45)
    ax.set_axisbelow(True)
    ax.legend(loc="upper center",bbox_to_anchor=(.5,-.10),ncol=1,frameon=False)
    ax.set_title("零位足底接触与重心 · SM30BL A/2" if family else "Neutral foot contact and COM · SM30BL A/2")
    fig.savefig(out/"foot_support.png",dpi=190)
    plt.close(fig)



def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--payload-g", type=float, default=250)
    p.add_argument("--payload-xyz", type=float, nargs=3, default=(-50,0,350))
    p.add_argument("--print-density", type=float, default=1.27, help="Effective print density in g/cm3")
    p.add_argument("--out", type=Path, default=OUTPUT/"validation")
    args=p.parse_args()
    if args.payload_g < 0 or args.print_density <= 0 or not np.isfinite([args.payload_g, args.print_density, *args.payload_xyz]).all():
        p.error("Payload, density and coordinates must be finite; payload >= 0 and density > 0.")
    layout=json.loads((OUTPUT/"frame/placement.json").read_text())
    joints, links=layout["joints"],layout["links"]
    patches={s:contact_patch(s) for s in ("left","right")}
    args.out.mkdir(exist_ok=True,parents=True)
    results={"inputs":{"payload_g":args.payload_g,"payload_xyz_mm":list(args.payload_xyz),"print_density_g_cm3":args.print_density}}
    with (args.out/"mass_items.csv").open("w",newline="") as mass_out, (args.out/"joint_gravity.csv").open("w",newline="") as torque_out:
        masses=csv.writer(mass_out); torques=csv.writer(torque_out)
        masses.writerow(["variant","item","body","mass_g","x_mm","y_mm","z_mm"])
        torques.writerow(["variant","case","joint","hold_Nm","rated_Nm","fraction_of_rated"])
        for variant,servo_g,kgfcm in [("A2",102,10),("A1_limited",96,8)]:
            rated=kgfcm*G/100
            items=mass_model(args,joints,links,servo_g)
            for item in items:
                masses.writerow([variant,item.name,item.body or "trunk_base",round(item.mass_g,4),*np.round(item.com_mm,3)])
            results[variant]={"pitch_sensitivity":pitch_sensitivity(items, joints)}
            for case in ("double","assisted_left","assisted_right"):
                data=static_solution(case,items,joints,patches,rated)
                for joint,v in data["joints"].items():
                    torques.writerow([variant,case,joint,v["hold_Nm"],round(rated,5),v["rated_fraction"]])
                results[variant][case]=data
                top=max(data["joints"].items(),key=lambda x:x[1]["rated_fraction"])
                print(variant,case,data["total_mass_g"],data["com_mm"],data["support_margin_mm"],top)
    plot_support(results, patches, args.out)
    write_report(results, args.out)
    (args.out/"gravity_results.json").write_text(json.dumps(results,indent=2)+"\n")


if __name__ == "__main__":
    main()
