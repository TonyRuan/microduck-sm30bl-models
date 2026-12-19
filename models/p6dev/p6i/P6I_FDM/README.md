# MicroDuck P6I · 双膝让位试配包

仅建议做断电局部试配。先用 gauges 的量规核对舵机，再用原大腿与左右新小腿验证全行程、输出轴和副轴同心度、支撑清理、线束和螺钉。若有阻滞，请停止试配。尚未实测层间强度、动态载荷和实际打印公差。起身会依赖限位承力，当前不建议整机批量打印或上电复现。

整机输入取 print 目录中的 27 种 STL，单位 mm，数量按 [打印件清单](打印件清单.csv) 共 83 件。相对上一版 vol3 的 MicroDuck_SM30BL_fit 仅替换 left_shin.stl、right_shin.stl 各一件。不要与 P6G 的旧头壳或旧分盘混用。两个 battery 占位样块及三个量规不计入装机。

按 0.4 mm 喷嘴、0.2 mm 层高、1.75 mm 丝材和材料密度 1.27 g/cm³ 估算。打印件净重 1,017.71 g，不含支撑、外沿和量规。包含电池 235 g、电控及其他硬件的整机估重 3,294.66 g。逐件切片与质量矩在 slicing。按打印姿态复切时应核对孔道、悬空边、薄筋、支撑可达性和层线。标称极限处小腿到 F01 固定座有 1.088 mm 名义间隙，大小腿间约 0.95 mm，需特别关注成型、安装误差和负载变形。

[双膝修改与有限元核验](knee/README.md)

![双膝截面](knee/knee.png)

基于 [Pollen Robotics MicroDuck](https://github.com/pollen-robotics/microduck_rl) 的 SM30BL 改制模型，衍生模型按 [CC BY-NC-SA 4.0](https://creativecommons.org/licenses/by-nc-sa/4.0/) 共享，见 licenses。
