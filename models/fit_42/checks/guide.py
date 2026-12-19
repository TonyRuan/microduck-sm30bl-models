from pathlib import Path
import json,shutil
R=Path(__file__).resolve().parents[1];P=R/'print';T=R/'training'
def get(p):return json.loads((R/p).read_text())
mass=get('assembly/dimensions.json')['fit_42']['printed_g']
solid=sum(x['volume_mm3']*x['installed']*.00127 for x in get('print/audit/mesh.json'))
steps=get('checks/all.json')
assert max(q['peak_mm3'] for q in steps)<.0001
seats=get('print/audit/bolt_access.json')
num=lambda k:sum(bool(r[k]) for r in seats)
for row in get('paths/yaw/geometry.json'):
 (R/'revisions'/(row['name']+'.json')).write_text(json.dumps(row,indent=2)+'\n')
p=P/'README.md'
src=(R.parent/'review_42/print/README.md').read_text()
reminders=src[src.index("## 首件"):src.index("## 哪些部位")]
reminders=reminders.replace('脚掌离最终位置约 2.1 mm 时，与 F03 的边缘仍有微小交叠，左约 0.00070、右约 0.00057 mm³。体积小不代表有装配公差。','脚掌内壁与 F03 外缘上端已做局部让位，滑入最后几毫米仍要留意。')
start='''# MicroDuck SM30BL · 42.3 cm 版打印与装配

**先校准，再试装左右髋，随后分批打余件。** 仅用本版 [STL](STL/) 的摆盘坐标文件。每件数量见 [整机 BOM](整机BOM.csv)。[改件对照](改件对照.csv) 列出相对 review_42 的全部改件。量规、左踝和髋部试装包中的正式件与本包相同，能复用的只计一次。

[双髋首件图解](../assembly/hips.md) · [装配演示](../assembly/assembly.mp4) · [顺序、分组与方向](接口装配次序.csv) · [膝螺钉位置](膝部侧向送钉.csv) · [装配体](../assembly/SM30BL.glb)

'''
main=f'''## 先把模组装好，再按顺序合拢

[接口装配次序](接口装配次序.csv) 的第一列是新版步骤。右手坐标系的 X 朝喙，Y 朝鸭子左侧，Z 向上。方向列给出接收件和随动组**离开装好位置**的方向，装入沿相反方向。每行所列接收件会带动已经连接的零件。第 11 步只补锁，31A 是两腿装好以后、合躯壳以前要做的一步。第 37 至 40 步是前脸收尾。

| 步骤 | 操作重点 |
| --- | --- |
| 1–11 | [头颈内架](../paths/head/头芯装配检查.md)。第 4 步内移 20 mm 同时向后 1 mm。新第 5 步先装空载架，第 6 步再合下喙舵机，旧编号 6、5 已对调 |
| 12–15、21–24 | 两边分别先装胫件、踝模组、大腿和髋俯仰模组。14、23 各有两颗螺钉需要从侧面送入 |
| 16–20、25–29 | 两侧依次装俯仰桥、偏航桥、偏航模组，再接大腿组，最后装脚。18 和 27 的 11° 是整组安装姿态。请按[双髋图解](../assembly/hips.md)操作 |
| 30、31、31A | 先左腿接腰梁，再合右腿。预放四枚螺母。如要测试配重，先装进托架。将托架从后向前平移，临时托住 |
| 32–34 | 先左躯壳后右躯壳，再锁托架、合颈。参考后载为 28 × 58 × 90 mm，合壳后无法直接向上取出，详见[后托和外壳](../paths/shell/README.md) |
| 35、36 | 下喙张开 20°，先右后左合头壳，回零后检查开合。机壳面板的四个短嵌件需提前压入 |
| 37–40 | [前面板与饰件](../paths/face/面板复核.md)均从前向后推入。面板先锁四颗螺钉，眼圈、相机片和灯片先试装再点胶。相机占位片底部名义余隙仅 0.03 mm |

[合拢检查](合拢检查.csv) 共计 {sum(r['poses'] for r in steps):,} 个采样位置。按直线行程或倾斜参数每 0.05 mm 检查一次，末端 5 mm 加密至 0.025 mm。保留已装模组的螺钉、刚性插头占位和在位的托架载荷。峰值单对交叠 {max(r['peak_mm3'] for r in steps):.8f} mm³，低于本次名义几何判据 0.0001 mm³。姿态检查以三角面接触筛选，再按实体交叠体积复核。采样间运动、打印收缩、装配偏角、工具手柄、柔性线束与承载后变形仍须实物验证。遇阻先退回查接触印。

'''
end=src[src.index('## 全套与紧固件'):src.index('## 复现与来源')]
end=end.replace('95 处',f"{num('L10')} 处").replace('40 处短工具和 39 处喂入',f"{num('driver')} 处短工具和 {num('shank_slide')} 处喂入").replace('audit/side_entry.json','膝部侧向送钉.csv').replace('先接两侧躯壳，再装电池与束带','先装配重与束带，再合两侧躯壳').replace('audit/assembly_test.json','audit/final_covers.json')
end=end.replace('本次 14 种修订及新版 F02 共 15 种替换','累计 19 种修订及新版 F02 共 20 种替换').replace('1346.55',f'{mass:.2f}').replace('1504.75',f'{solid:.2f}')
end=end.replace('脚掌和三种试件不开支撑和附着边，其他件允许全局支撑','脚掌、三种试件及 F03、F04 不生成支撑，其余按[打印复核](打印复核.csv)核对').replace('足够支撑。','足够支撑。')
p.write_text(start+reminders+main+end+'''## 复现与来源

完整工作区中，collect.py、reslice.py 与 verify.py 汇集文件并核对切片。装配复测从 checks/joined.py 和 checks/export_plan.py 启动。压缩包用于打印及查看记录，重新建模的脚本依赖工作区内的历史 CAD 和工具。切片参考引擎为 @mosaicslicer/curaengine 0.0.3。

'''+src[src.index('外观沿用并改造'):])
