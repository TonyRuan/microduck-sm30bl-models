# MicroDuck · SM30BL 机械设计

**当前推荐 [42.3 cm 装配修订版](fit_42/README.md)。** 上轮 14 处装入问题已逐项做过数字复测，保留 SM30BL 和原外廓。先用[双髋试装包](fit_42/delivery/SM30BL_Hips.zip)检查真实间隙与偏航桥受力，再分批使用[整机打印包](fit_42/delivery/SM30BL_Assembly.zip)。[装配演示](fit_42/assembly/assembly.mp4) · [新版步行仿真](fit_42/training/results/walk.mp4) · [独立训练包](fit_42/delivery/SM30BL_RL.zip)

## 历史版本与对照

[上一轮装配审查](review_42/README.md)保留初始问题和试验记录。以下历史文件仅作对照，请勿混用同名打印件。

原机械[42.3 cm 缩小版](compact_small/README.md)保留 15 颗 SM30BL 和两只脚踝的从动轴承。五项双足动作已经过数字检查，实物行走待验证。[三版同尺对照](compact_small/outputs/views/三版实际尺寸.png) · [五项动作动画](compact_small/outputs/views/双足动作.gif) · [完整设计包](MicroDuck_SM30BL_缩小版.zip) · [左脚踝首件](MicroDuck_SM30BL_缩小版_左脚踝首件.zip)

42.3 cm 版另有可独立运行的 MuJoCo 整机训练环境，含双脚平衡与前进任务、站立策略权重和 CAD 干涉检查。[强化学习仿真包](MicroDuck_SM30BL_强化学习仿真包.zip) · [运行说明](compact_small/simulation/README.md) · [策略横推回放](compact_small/simulation/results/balance.mp4)

步行修订版已按 CAD 修正左右髋的躯干让位，并重建足底接触。模型在额定扭矩约束下实现了双脚交替行走，实机持续出力仍待验证。[修订后的步行训练包](MicroDuck_SM30BL_步行验证与强化学习包.zip) · [20 秒 PPO 行走录像](compact_small/walking/results/ppo_walk.mp4) · [模型验收与复现](compact_small/walking/README.md)

上一版为[47.6 cm 紧凑版 SM30BL · 家用 FDM](compact/README.md)，高 475.8 mm，以官方模型的 1.80 倍外形为基准。[看整机比例对照](compact/outputs/views/整机比例对照.png) · [完整设计包](MicroDuck_SM30BL_紧凑FDM版.zip)

## 上一版 · 开放骨架 SM30BL 十五轴机械样机

这套模型面向愿意放大机身、使用 15 颗 SM30BL 的个人复刻。双脚零位下整机高 715.8 mm，前后长 357.8 mm，左右宽 191.5 mm。每条腿 5 轴，颈、头和下喙共 5 轴。整机 STEP 含 153 个实体，单位 mm，包含舵机、金属舵盘、轴承和从动短轴的装配几何。小螺钉在 BOM 及独立干涉占位中表达。

![整机及单关节](outputs/views/设计总览.png)

| 用途 | 文件 |
| --- | --- |
| 用 Fusion、FreeCAD 等查看或拆分整机 | [整机 STEP](outputs/assembly/Microduck_SM30BL.step) |
| 旋转查看轻量模型 | [整机 GLB](outputs/assembly/Microduck_SM30BL.glb) |
| 先做一个关节 | [首件试装](outputs/joint/首件试装.md) · [首件打印件](outputs/joint/print/) · [单关节 STEP](outputs/joint/joint_assembly.step) |
| 采购与加工 | [整机 BOM](BOM.csv) · [J04 轴销加工图](outputs/joint/J04_drawing.svg) |
| 打全套机械件 | [关节](outputs/joint/print/) · [机架](outputs/frame/print/) · [外壳、喙及双脚](outputs/skin/print/) |
| 装骨架及设定机械限位 | [骨架装配与运动范围](outputs/frame/装架与活动范围.md) · [外壳装配](outputs/skin/装配与打印.md) |
| 核对性能边界 | [双足静载与逐轴力矩](outputs/validation/static_loads_zh.md) · [单足姿态及过渡](outputs/validation/single_support_zh.md) |

## 结构及来源

Pollen Robotics 发布了仿真 STL 和 MJCF，并说明生产用机械图纸未公开。这里从固定版本的官方模型提取关节树、各转轴正向，以及头盖、背罩、喙和脚的外形轮廓。为容纳 SM30BL，重新布置了轴心、机架和各段长度，并将外形重建成可拆薄壁件。实物是开放式骨架，颈部和腿部的机构外露。头盖保留观察孔。电池、电控板和相机的实际支架取决于所选器件。[官方发布说明](https://pollen-robotics.com/microduck/press-kit/#specs) · [采用的官方源版本](https://github.com/pollen-robotics/microduck_rl/tree/5cb94acc14fdaeca0e0e2b20e076b18761db0aaf/src/mjlab_microduck/robot/microduck)

每个关节使用舵机原有四个安装耳。前端采用飞特金属舵盘，后端用 Ø5 钢短轴和 625-2RS 支撑旋转叉架，保留后盖和线束插口。主设计采用 SM-30BL-C001 A/2 的孔位与 M3 螺纹舵盘。旧特别限流版的舵盘孔和额定力矩与其不同，试配前先核对实物。A/2 为 9–12.6 V、RS-485 接口，本文静载计算按 12 V 额定值。实际系统需选匹配的舵机总线、电源与上位控制，并逐轴校准。原 MicroDuck 的 DYNAMIXEL 控制配置和步态参数均须重新适配。[飞特规格](https://ftservo.github.io/ftservo-wiki/products/models/sm-30bl-c001/main/) · [飞特旧版规格](https://www.feetechrc.com/Data/feetechrc/upload/file/20221022/6380202995592078805699797.pdf)

## 数字验证

- **装配。** 整机 STEP 重新导入后读回 153 个实体，与 STL 集合的包围尺寸相符。中立位的实体相交检查通过。每轴独立扫角、整机多轴组合及边界采样共 3,166 个姿态，计算包含跨模块紧固件和后插头占位。宽范围试验中，将髋部各轴也独立放宽到 ±10° 后，128 个组合有 22 个发生双腿干涉。两组收紧髋部内摆的组合各 512 个样本通过。各轴同时动作时以具体轨迹为准。[整机导入复核](outputs/validation/assembly_test.json) · [姿态记录](outputs/frame/motion-check.json)
- **打印。** 正式塑料件共 93 件，即 5 种通用关节件各 15 件、13 个机架件各 1 件、5 个外壳及脚部件各 1 件。另有一个孔径试片。23 种正式件加试片均已逐件用 CuraEngine 在 220 × 220 × 250 mm 虚拟打印机上生成有效挤出路径。喷嘴 0.4 mm，层高 0.2 mm。实际床面、材料、支撑、尺寸补偿与层间强度仍需首件确认。[关节切片](outputs/joint/print/slice_check.json) · [机架切片](outputs/frame/print/slice_check.json) · [外壳切片](outputs/skin/print/slice_check.json)
- **载荷。** 以标准 A/2 舵机、按实心 PETG 计的打印件、250 g 电控及电池预算估算，整机约 3.43 kg。双脚零位时重心投影在支撑边界内约 44.8 mm，最吃力的颈俯仰约 0.454 N·m，占该舵机 12 V 额定值的 46%。另找到一个无碰撞的左脚单足静态姿态，右脚离地约 38.6 mm。验证从双足到该姿态的 21 个直线插值样本时，有 10 个需要额外支撑维持平衡。[质量与假设](outputs/validation/static_loads_zh.md) · [单足完整数据](outputs/validation/single_support.json)

## 首次制作

先打印轴承孔径试片、一个模块和一只脚掌，配一颗实物舵机、一只轴承及一根加工钢轴。重点验证舵盘确为 M3 螺纹、叉架自然合拢、端面高度正确、压盖与从动轴转动顺畅，并带真实线束小角度运行。再复制其余 14 个模块，可避免把同一处打印偏差放大到全机。轴承径向载荷、打印件疲劳、紧固件松动、铜嵌件拉拔、电控热负荷、抗跌落及行走均待样机试验。

## 模型重建与许可

尺寸和拓扑可在 [关节生成器](work/joint/build_joint.py)、[机架生成器](work/frame/build.py)及[外壳生成器](work/skin/generate.py)中修改。STEP 中关节和机架为 CAD 实体，网格还原的壳件为三角面实体。重新生成顺序和工具版本见[重建说明](work/重建说明.md)。

本个人制作包的整机组合和所有由 Pollen Robotics 外形派生的模型按 **CC BY-NC-SA 4.0** 提供，需署名、非商业使用并以相同许可分享改作。Pollen Robotics 保有原始网格版权，变更内容如上。上游软件和描述文件依其 Apache-2.0 条款；飞特图纸及产品规格由原发布方持有。[模型许可](sources/microduck/LICENSE-MODELS.md) · [CC BY-NC-SA 4.0](https://creativecommons.org/licenses/by-nc-sa/4.0/) · [飞特资料来源](sources/servo/README.md)
