"""Produce the first physical fit kit from the released ankle, foot and shank files."""
import json
from pathlib import Path
from zipfile import ZipFile,ZIP_DEFLATED
from assemble import glb
from reference import ROOT,OUT,mesh_part
import numpy as np

def main():
    base=OUT/'assembly'
    parts=json.loads((base/'parts.json').read_text())
    joints=json.loads((OUT/'frame/placement.json').read_text())['joints']
    centers={}
    for side,sign in [('left',1),('right',-1)]:
        key=side+'_ankle'
        fitted={p['part']:mesh_part(p).center_mass for p in parts if p['name'].startswith(key+'__')}
        shaft=np.array(joints[key]['axis'])
        horn=fitted['REF_SM30BL_horn'];bearing=fitted['REF_MR105ZZ']
        lateral=(horn[1]-bearing[1])*sign
        deviation=float(np.linalg.norm(np.cross(horn-bearing,shaft)))
        assert lateral>0 and deviation<.005,(side,lateral,deviation)
        centers[side]=dict(horn_center_mm=horn.round(5).tolist(),inner_bearing_center_mm=bearing.round(5).tolist(),
            center_to_center_mm=round(float(np.linalg.norm(horn-bearing)),3),axis_offset_mm=round(deviation,6))
    (OUT/'validation/双脚踝支撑.json').write_text(json.dumps(dict(note='Measured on the left and right fitted zero-pose geometry. Ring/horn mass centroids represent axial center planes. Printed tolerances, shaft runout and elastic deflection require physical measurement.',sides=centers),ensure_ascii=False,indent=2)+'\n')
    ankle=[p for p in parts if p['name'].startswith('left_ankle__') or p['name'] in ('left_foot','left_shin')]
    assert len(ankle)==11
    preview=base/'左脚踝首件.glb'
    glb(ankle,preview)
    files={f'打印/{p.name}':p for p in (OUT/'joint/print').glob('*.stl')}
    files.update({f'量规/{p.name}':p for p in (OUT/'joint/fit').glob('*.stl')})
    for name,p in [('left_foot',OUT/'skin/print'),('left_shin',OUT/'frame/print')]:files['打印/'+name+'.stl']=p/(name+'.stl')
    files['左脚踝首件.glb']=preview;files['关节分解.png']=OUT/'views/单边轴支承.png';files['单轴材料.csv']=OUT/'joint/单轴材料.csv'
    target=ROOT/'MicroDuck_SM30BL_缩小版_左脚踝首件.zip'
    guide='''# 缩小版左脚踝首件

包内有六个装机打印件（F01–F04、左脚掌、左小腿连杆），另有一个配合试片及两个可选量规。STL 单位为毫米。所有文件均按实际装配尺寸导出，请按 100% 打印。

1. 先用量规试实际舵机的安装耳和圆舵盘，再用试片试轴承与螺纹嵌件。此设计采用 SM-30BL-C001 A/2 的四孔金属圆舵盘。不同版本的舵盘应以实物为准。
2. 单个脚踝装一颗 SM30BL、一颗 MR105ZZ、一个外径5、内径约3.2、长8 mm的金属隔套。其余关节内五金见单轴材料表。两个外接端另需共八套 M3×8 低圆头螺钉与普通 M3 螺母。
3. F01 接左小腿，F02 活动叉接脚掌。将需用的防转螺母预先放入各自槽中。轴承装在朝两脚之间的一侧，轴套与活动叉锁在一起。打开 GLB 可旋转查看相对位置。
4. 先试装再锁紧。脚底四颗螺钉应沉入脚掌；用外部支撑卸载并低速试转，核对内侧轴套转动、舵盘方向、插头及线束余量。数字计算未覆盖打印层间强度、轴承实物公差、电机温升或整机步态。

脚掌基于 Pollen Robotics MicroDuck 公开网格改作。本包整机派生模型适用 CC BY-NC-SA 4.0。上游、各件图纸与整机动作记录均收在完整设计包。
'''
    with ZipFile(target,'w',compression=ZIP_DEFLATED,compresslevel=5) as z:
        z.writestr('先读我.md',guide)
        for name,p in files.items():z.write(p,name)
        z.write(ROOT/'sources/microduck/LICENSE-MODELS.md','模型许可.md')
    with ZipFile(target) as z:assert z.testzip() is None
    print(target.name,target.stat().st_size,flush=True)

if __name__=='__main__':main()
