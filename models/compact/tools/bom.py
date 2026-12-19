"""Count external module interfaces from the manufactured part set."""
import csv
import json
from pathlib import Path

BASE=Path(__file__).resolve().parents[1]
OUT=BASE/'outputs'
def read(p): return json.loads(p.read_text())
def main():
    layout=read(OUT/'frame/placement.json')
    hips=read(OUT/'thigh/parts.json')
    skins=read(OUT/'skin/parts.json')
    internals=[rec for rec in read(OUT/'joint/joint_parts.json')['parts'] if rec.startswith('F0')]
    n=len(layout['joints'])
    sites=[]
    for p in layout['links'].values():
        sites.extend((a['joint'],a['local_port']) for a in p['ports'])
    for p in hips:sites.extend((a['joint'],a['port']) for a in p['ports'])
    sites.extend((a['joint'],a['local_port']) for a in layout['skin_ports'].values())
    assert len(set(sites))==len(sites) and n==15
    nports=len(sites); fast=4*nports
    verify=OUT/'validation/ports.json'
    if verify.exists(): assert read(verify)['total_port_bolts']==fast
    rows=[]
    def add(kind,item,spec,rate,total,unit,note=''):
        rows.append((kind,item,spec,rate,total,unit,note))
    for name in internals:
        add('关节打印件',name,'outputs/joint/print/'+name+'.stl','每轴 1',n,'件','PETG 或适宜的 PA')
    for name in layout['links']:
        add('机架打印件',name,'outputs/frame/print/'+name+'.stl','每个文件 1',1,'件','PETG')
    for p in hips:
        name=p['name'];add('大腿打印件',name,'outputs/thigh/print/'+name+'.stl','每侧 1',1,'件','PETG；左右件按名识别')
    for p in skins:
        name=p['part'];add('外壳及脚打印件',name,'outputs/skin/print/'+name+'.stl','每个文件 1',1,'件','含左右脚、活动下喙与装饰嵌件')
    add('托架打印件','rear_tray','outputs/tray/print/rear_tray.stl','每机 1',1,'件','PETG；固定在躯壳的后部四孔')
    add('试配件','FIT_coupon','outputs/joint/print/FIT_coupon.stl','首件一次',1,'件','正式材料数之外；孔径、热熔和六角槽试片')
    add('可选量规','G1_ear_spacing / G2_horn_PCD','outputs/joint/fit/ 两文件','核对舵机附件时各 1',2,'件','可选；不装机')
    add('成品件','Feetech SM30BL','按 SM-30BL-C001 A/2 图纸','每轴 1',n,'颗','A/1 特别限流版的舵盘孔需额外核对，额定扭力亦不同')
    add('成品件','金属圆舵盘','6T 六角/Ø23圆盘/Ø16.5 节圆 4-M3','每轴 1',n,'个','先确认舵机随附件')
    add('成品件','原配中心螺钉','M3×6','每轴 1',n,'颗','飞特附件；与下面四颗外围沉头分开使用')
    add('成品件','微型轴承','MR105ZZ，5×10×4 mm','每轴 1',n,'个','直外圈、两面防尘盖')
    add('成品件','无螺纹金属圆隔套','标称外径5 / 孔3.1–3.3 / 长8 mm','每轴 1',n,'个','如 Harwin R30-6200814；和实际轴承配对检查滑配与晃动')
    add('紧固件','M3 小平垫','Ø3.2 × Ø6 × 0.5','每轴 1',n,'个','从动螺栓头下，外径和厚度影响轴承端面间隙')
    add('紧固件','M3×14 低圆头','头径 ≤5.7、头高 ≤1.65','轴套每轴 1 + 后托架 4',n+4,'颗','套筒内 15，托架 4')
    add('紧固件','M3×8 低圆头','ISO 7380-1，头径 ≤5.7、头高 ≤1.65',
        f'{nports} 个模组接口每处 4 + 可拆面板 4',fast+4,'颗',f'模组 {fast}，面板 4。模组外接片厚 3.5 mm')
    add('紧固件','M3×12 沉头','DIN 7991 或等效90°','每轴 4',n*4,'颗','舵机耳')
    add('紧固件','M3×6 沉头','DIN 7991 或等效90°','每轴 4',n*4,'颗','驱动臂到原厂舵盘外圈')
    add('紧固件','M3×8 沉头','DIN 7991 或等效90°','每轴 2',n*2,'颗','F03 到 F02 的顶部嵌件')
    add('紧固件','M2×8 沉头','90°，配对 M2 普通螺母','每轴 2',n*2,'颗','轴承压盖')
    add('紧固件','M3 普通六角螺母','对边 5.5、高 2.4 mm',
        f'耳部每轴 4 + 轴套每轴 1 + 接口 {fast} + 托架 4',n*5+fast+4,'枚','使用普通薄尺寸六角，按已用接口装入防转槽')
    add('紧固件','M2 普通六角螺母','对边 4、高 1.6 mm','压盖每轴 2',n*2,'枚','从舵机腔侧放入后横梁')
    add('紧固件','M3 热熔铜螺母','RX-M3×5.7；外径 4.6 mm','每轴 2',n*2,'枚','F02 顶部，Ø4.0 / 6.8 深导孔')
    add('紧固件','M3 短热熔铜螺母','长度 4 mm，厂家适配 Ø4.0 导孔','面板每机 4',4,'枚','灰色面板的壳体连接。盲孔深 5.4 mm')
    add('布线及固定','可拆束带','宽 10–12 mm，带厚 <4.8 mm','后托架 2',2,'条','长短按电池或等效配重选；上下两排 4.8×13 槽')
    add('布线及固定','可移除胶点','适用于打印材料','按需要','按需','份','固定可拆装饰眼圈、摄像头和灯盖占位片')
    add('电控及线束','RS-485 主控、适配器、供电及实际线束','按飞特 SM30BL 接线与所选实物','电控配置与安装走线决定','按需','套',
        '线长、插头、供电预算用实物核对；静载估算用集中质量，不含已指定电控产品')
    add('打印耗材','PETG 或经实物验证的材料','0.4 mm 喷嘴基准','按自己的材料、壁数、支撑与余量切片','按需','卷','结构件要求首件测试；线材卷数未估')
    with (BASE/'整机BOM.csv').open('w',encoding='utf-8-sig',newline='') as f:
        w=csv.writer(f);w.writerow(['分类','物料 / 零件名','规格 / 文件','每组数量及计算','整机数量','单位','用途与采购注意']);w.writerows(rows)
    print('print SKUs',len(internals)+len(layout['links'])+len(hips)+len(skins)+1,
          'installation prints',len(internals)*n+len(layout['links'])+len(hips)+len(skins)+1,'ports',nports,'bolt groups',fast)
if __name__=='__main__':main()
