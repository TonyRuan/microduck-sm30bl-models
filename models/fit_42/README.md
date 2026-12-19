# MicroDuck 42.3 cm · SM30BL 装配与步行复核

**上轮 14 处都已在名义 CAD 中找到装法。建议先做双髋试装。** 机身没有放大，15 根轴线、关节支撑方案和五金规格保持原样。右侧腰梁的装入余量和偏航桥的单向刚度仍须实物确认。整机尚未实打，仿真不能代替承载验收。

| 用途 | 文件 |
| --- | --- |
| 先试双髋 | [试装包](delivery/SM30BL_Hips.zip) · [步骤图](assembly/hips.md) · [分组用量](print/双髋试装清单.csv) · [70 秒装配演示](assembly/assembly.mp4) |
| 整机装配 | [整机打印包](delivery/SM30BL_Assembly.zip) · [GLB 总装](assembly/SM30BL.glb) · [打印指南](print/README.md) · [装配次序](print/接口装配次序.csv) · [BOM](print/整机BOM.csv) |
| 复验步行 | [独立强化学习包](delivery/SM30BL_RL.zip) · [复现与校准](training/README.md) · [20 秒回放](training/results/walk.mp4) · [脚部慢放](training/results/footwork.mp4) |
| 检查实物 | [舵机与单轴预装](servo/README.md) · [左踝六件](first_fit/README.md) · [硬件配重](hardware/README.md) · [压缩包校验值](delivery/SHA256SUMS.txt) |

## 相对 review_42 的变化

整机零位前后 × 左右 × 高度仍为 **230.32 × 257.20 × 422.91 mm**。按同一切片口径，装机打印件从 1346.55 减至 1335.60 g，整机估重从 3.5285 降至 **3.5176 kg**。局部挪动两条髋桥后筋，后托架增加约 2.41 g，四块髋桥合计减约 4.16 g，整机合计减约 10.94 g。按每颗舵机 102 g，后载 250 g，尚未实称。[尺寸和估重](assembly/dimensions.json) · [15 种改件明细](print/改件对照.csv)

| 旧编号 | 数量 | 改动和验证 |
| --- | ---: | --- |
| 16、17、19、25、26、28 | 6 | 双髋局部减材，偏航桥改从后侧滑入。偏航桥和俯仰桥各保留两组四孔承台，接腿时从前上方合入 |
| 30 | 1 | 左髋接腰梁改为斜向合拢，连同右侧第 31 步一起优选方向。腰梁及固定座沿用上版 |
| 2、4、6 | 3 | [头芯](paths/head/头芯装配检查.md)三块连接件局部让位。先装空载架，后装喙舵机，新步骤 5 和 6 与旧编号相反 |
| 32、33、35、36 | 4 | [左右躯壳和头壳](paths/shell/README.md)内侧让位。躯壳先左后右，头壳先右后左，装头壳时下喙开 20° |

另对 18、27 两处倾斜装入保留 11°，偏航桥给 F03 两侧留出约 0.30 mm。拆掉右桥仅靠极薄截面连接的残片。两脚内壁小幅让位，脚底和从动轴承保持不变。整机复核增加后托架与[前脸饰件](paths/face/面板复核.md)。第 31 步后先放后托架，四枚螺母和参考载荷随托架一起从后方推入。面板及三件装饰最后从前向后装入。

## 检验范围和首件判据

- [40 段移动](print/合拢检查.csv)共 53,140 个采样位置，另有一处闭环补锁。上一轮 14 处均未检出正体积交叠。全套唯一超过记录精度的交叠为面板贴合处约 0.0000043 mm³。[路径数据](checks/all.json) · [装配分组](assembly/paths.json)
- [144 颗模组螺钉](checks/all_bolts.json)已按工序复查。140 颗有直线进钉通路，4 颗需按[侧向方向表](print/膝部侧向送钉.csv)送至膝孔。另查 [4 颗面板和 4 颗托架螺钉](print/audit/final_covers.json)。不含工具手柄、实际线束弯曲、打印变形。不得依靠螺钉强拉合拢。
- [安装间隙](checks/inserts.json)中，腰梁经过左、右髋横滚固定座分别约 0.44、0.19 mm。单轴裸叉装入时螺母与固定座约 0.18 mm。建议先用量规核对 SM30BL-C001 A/2 安装耳、原配盘和轴承孔，再试左侧 2 颗舵机与 10 个打印件，之后上右侧和腰梁。两侧均应能无硬压落座和回转，检查接插件、支撑残留、孔边和偏载。
- [偏航桥刚度](paths/yaw/README.md)是实物试验优先项。1.05 mm 网格下，旧有 97 组准静态载荷的峰值平移左侧 0.805→0.680、右侧 0.679→0.656 mm。按 X、Y、Z 单方向加载时刚度下降 31%–48%。同一方法下[左俯仰桥](checks/stiffness/left_roll_pitch.json)和[右俯仰桥](checks/stiffness/right_roll_pitch.json)的单向刚度下降约 0.2%–1.8%。均质线弹性模型未模拟层间开裂和落脚冲击，需检查后筋、各方向变形和卸载残余。

## 强化学习验证

以新版 STL 和切片净重重建 16 个刚体的质心、质量、惯量、站立预载和相关碰撞网格。详细检测含 281 组几何，覆盖端口螺杆、托架与面板五金、后载占位。[零位静态检查](checks/static_extended.json)保留 23 个同一刚体内的微小贴面交叠，最大 0.00272 mm³。按每 0.5° [独立扫查同模组活动件](checks/internal_pairs.json)未见相交。

三组残差 PPO 均重新训练，交付种子 7。自由基座、地面接触，20 秒前移 1.563 m，侧移 24.2 mm，左右脚 59、60 次前向落脚，118 次相邻落脚全部交替。5 个初速扰动也都走满 20 秒。[每毫秒检查](training/results/verified_full_cad.json)标称轨迹共 20,001 帧，未检出跨模组运动件表面相交。[228 个姿态的距离抽查](checks/clearance.json)发现最小约 0.422 mm，在偏航桥与躯壳之间。该距离未计承载变形。

**仅适合受限步行与仿真研究。** [膝关节](training/results/drive.json)两侧分别约有 30.9% 和 25.9% 的采样达到扭矩限制。[敏感性复测](training/results/sensitivity20.json)显示扭矩降低 10% 后 8.06 秒偏航超限，额外 20 ms 延迟时 3.22 秒左膝超出步行范围。全角度随机组合有 189/256 触发相交检查。保留步行限位和 CAD 检查。传感器、线束和实际驱动尚未标定，控制流不得直接下发实机。

## 工作区复核

完整工程从 print/audit 的 collect.py、reslice.py、verify.py 汇集和复切。随后依次运行 checks/assemble_review.py、fastener_guard.py、joined.py --step .05、export_plan.py、dimensions.py、guide.py、pilot_bom.py。重新生成会改变模型和校验值，需在工程副本上操作并重训。主路径使用 checks/sequence.json 和各 paths 子目录的 solution.json，原始 order.json、routes.json 是历史搜索输入。压缩包已排除早期候选件。只以 print/STL 的打印姿态摆盘。

上游为 Pollen Robotics 的 [MicroDuck](https://github.com/pollen-robotics/microduck_rl)，本项目修改机架、舵机支撑、外壳及动力学模型，衍生模型按 [CC BY-NC-SA 4.0](https://creativecommons.org/licenses/by-nc-sa/4.0/) 共享。见[原始许可](training/licenses/UPSTREAM_MODELS.md)。
