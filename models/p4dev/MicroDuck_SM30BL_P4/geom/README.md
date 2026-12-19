# 装配实体交叉复核

运动学从两个 MJCF 的实体网格、连接层级和关节坐标重建。hardware.npz 补充各轴的固定端和旋转端零件。无护杠 280 组，有护杠 286 组。后托附加软垫、绑带、出线占位与护杠新紧固件分别见[后托](../battery/README.md)和[护杠](../rails/validation.md)。本项用 FCL 查不同连杆之间的三角面相交，底面高度由 CAD 顶点计算。相邻连杆用几何签名匹配的角区间缓存剔除能确认分离的面组，其余逐姿态检测。允许同轴轴承和隔套之间的设计套合。可用 --exact 关闭区间缓存交叉验证，耗时明显增加。

从本目录运行以下示例。--stride 1 为记录的每个物理步。--stride 20 仅适合预览。

```sh
python -m pip install -r requirements.txt
python cadcheck.py ../results/walk.npz -o walk_review.json
python cadcheck.py --xml ../simulation/trainer.xml ../recovery/results/ff.npz ../recovery/results/back.npz -o rise_review.json
python preview.py
```

结果在 [checks](../checks/) 中，以 cad_ 开头、_full.json 结尾。数据中的 outside_xml 是角限位统计，不能当成面相交计数。主机步行下喙闭合端最大软越限约 0.0051°，步态验收保留闭口容差。记录内存在微量地面压入，详见 min_ground_mm。逐毫秒采样不保证帧间连续无碰撞，也没有把打印公差、线束变形、轴松旷、壳体受力弯曲或真实落地冲击算作刚性网格。GLB 是含参考五金的装配浏览文件，单位米，禁止整机直接切片。
