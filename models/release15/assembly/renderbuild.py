from pathlib import Path
src=Path('../../fit_42/checks/illustrate.py')
s=src.read_text().replace('ROOT=Path(__file__).resolve().parents[1]',"D0=Path(__file__).resolve().parent; ROOT=D0.parents[1]/'fit_42'").replace('case={', "D=D0/'guide'\ncase={")
s=s.replace('    if not r.get(','''    if r['seq'] in (30,31):
        s=-1 if r['seq']==30 else 1
        return np.eye(3),np.array([-q*.4,s*np.interp(q,[0,5,10,120],[0,3.5,5,60]),np.interp(q,[0,5,10,120],[0,2.5,7.5,90])])
    if not r.get(''')
s=s.replace("labels={","cjk.update({1:'头部俯仰轴',3:'头部侧倾桥',7:'下喙',8:'后颈梁',9:'颈部俯仰轴',10:'前颈梁',12:'左侧小腿',13:'左踝与小腿',14:'左侧大腿',15:'左髋俯仰轴',20:'左脚',21:'右侧小腿',22:'右踝与小腿',23:'右侧大腿',24:'右髋俯仰轴',29:'右脚',34:'颈部与腰梁'})\nlabels={")
s=s.replace("    if i in [16,25]:",'''    if i==10:return ['先装前颈梁的头端。','第 11 步保持姿态不动，','补锁下端四颗螺钉。']
    if i in [13,22]:return ['从上向下，稍向后移。','先固定小腿，脚掌待髋部','装好以后再从下方滑入。']
    if i in [14,23]:return ['第 3、4 孔需要侧送。','让螺尖离孔口约 2 mm，','对孔后沿轴向拧入。']
    if i in [20,29]:return ['脚掌由下向上滑入。','检查脚内壁和驱动板上端，','以四颗低圆头螺钉锁紧。']
    if i==34:return ['从后向前连接躯干与颈部，','或固定躯干，让头颈组件','从前向后移入。']
    if i in [16,25]:''').replace('四孔先锁紧，再试装眼圈、','四孔先起扣，再交叉轻锁。').replace('相机占位片和灯片。','检查螺钉不会顶到孔底。').replace('向前、右、下三个方向合入。','按双髋图解分三段平移。').replace('留出插头和螺钉的空间。','按双髋图解分三段平移。').replace('剩余行程 q','路径参数 q').replace('移动件','主要移动件')
s=s.replace("    spec=mj.MjSpec.from_file(str((T/'model/scene.xml').resolve()))",'''    src=D0.parents[1]/'form15/scene/plain.xml'
    import xml.etree.ElementTree as ET
    xml=ET.parse(src)
    for z in xml.findall('asset/mesh'):
        k=z.get('name')
        z.set('file',str((src.parent/z.get('file')).resolve()) if k not in ('trunk','left_foot','right_foot') else str((D0.parent/'cad'/(k+'.stl')).resolve()))
    spec=mj.MjSpec.from_string(ET.tostring(xml.getroot(),encoding='unicode'))''')
s=s.replace("geo=[(m.geom('vis_'+p['name']).id,p['name'].split('__')[0]) for p in art]","geo=[(g,m.geom(g).name[4:].split('__')[0]) for g in range(m.ngeom) if m.geom(g).name.startswith('vis_')]")
s=s.replace('for i in [16,17,18,19,25,26,27,28,30,31,2,4,6,5,310,32,33,35,36,370]:','for i in [u["seq"] for u in port[:38]]:').replace('if test and i not in (16,17,18,19,32,35):continue','print(i,flush=True)').replace('dist=min(r[','dist=max(28,min(r[').replace('56 if i<30 else 90)','56 if i<30 else 90))').replace('cam.azimuth={16:','cam.azimuth={1:105,3:246,7:202,8:54,9:149,10:161,12:240,13:236,14:202,15:220,20:212,21:104,22:124,23:105,24:114,29:104,16:').replace('q=dist*(1-p);rr,t=transform(r,q)',"q=dist*(1-p) if i not in (30,31) else np.interp(p,[0,.54,.81,1],[120,10,5,0]);rr,t=transform(r,q)")
s=s.replace('if i in (4,6,5):cam.distance=.47','if i in (4,6,5,7,8,9,10,12,13,14,15,20,21,22,23,24,29):cam.distance=.478').replace('if 32<=i<=36:','if i==310:cam.azimuth=16\n            if 32<=i<=36:')
s=s.replace('if f==32:img.save', 'if f==32:img.save')
Path('illustrate.py').write_text(s)
