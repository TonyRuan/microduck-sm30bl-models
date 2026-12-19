from model import *
tags=dict(zip(N,['edge26_66','edge26_66','face43','11044']))
summary={}
for k,t in tags.items():
    folder=D/'trials'/t
    row=json.loads((D/(k+'.json')).read_text());r=json.loads((folder/(k+'.json')).read_text());checks=[json.loads(f.read_text())for f in sorted(folder.glob(k+'_check_*.json'))]
    for name in ['print','cad']:
        assert r['sha256'][name]==hashlib.sha256((D/name/(k+'.stl')).read_bytes()).hexdigest()
    audit=('由早于 P6D 开孔的 P6B/C 母体重建。保留髋部、托盘、前端接口及'+('左上原生环孔'if k=='body_L'else'右上原生双阶梯孔及装配避让')+'，缺少可安全回填的证据。顶和侧壁向内增加 928 mm³ 设计空间，前端不向内长。')
    note='仅离散姿态检查新增内壁，未覆盖全部关节姿态和线束。'
    if k=='face':
        audit='补回早期手工五槽和三圆孔，保留四处安装孔。实体亏格从 12 降为 4。可在原有浮雕高度范围内局部增厚。'
        note='对照件，质量和最差局部刚度均劣于 P6G，保留旧件。'
    if k=='lower_bill':
        audit='早期手工三槽和两道中间筋一并开放为变量，腹面补入 12698 mm³ 设计空间，保留铰轴、法兰及咬合缘。'
        note='深凹槽需查看切片支撑路径，清理时勿以薄筋为支点。'
    m0=json.loads((P/'alltop/P6G_FDM/checks/slicing'/(k+'.json')).read_text())
    m1=json.loads((D.parent/'slices'/r['sha256']['print'][:16]/(k+'.json')).read_text())
    summary[k]=dict(min_ratio=min(min(q['relative_stiffness']) for q in checks),variables=row['variables'],iterations=row['iterations'],audit=audit,method='三维 HEX8 单元逐体素独立 SIMP，多载荷柔度优化，XYZ 三维密度等值面提取，回读最终 STL 与 P6G 对照。',note=note,record=t,checks=checks,geometry=r,original_mass_g=m0['mass'],candidate_mass_g=m1['mass'])
    print(k,summary[k]['min_ratio'],summary[k]['variables'],m0['mass'],m1['mass'],[q['same_load_counts']for q in checks])
save(D/'summary.json',summary)
