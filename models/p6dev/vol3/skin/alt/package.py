from model import *
k='body_L';t='edge26_66';f=D/'trials'/t
def read(p):return json.loads(p.read_text())
r=read(f/'body_L.json');checks=[read(q)for q in sorted(f.glob('body_L_check_*.json'))]
for key in ['print','cad']:assert r['sha256'][key]==hashlib.sha256((D/key/'body_L.stl').read_bytes()).hexdigest()
m0=read(P/'alltop/P6G_FDM/checks/slicing/body_L.json')
m1=read(f/'slice.json')
assert m1['sha256']==r['sha256']['print'] and m0['settings']==m1['settings']
row=read(D/'body_L.json')
audit='由早于 P6D 开孔的 P6B/C 母体重建，保留髋部、托盘、前端接口及左上原生环孔。顶部可向内增厚。实测两处与膝部碰撞的体积包围盒向外扩 1.20 mm，盒内剔除超出 P6G 的材料，同时取消下部侧壁增厚。'
note='两点姿态下与左膝机壳、随动硬件、轴的三处新增交叠已消除，单独替换左壳时左腿三组联动共 867 姿态无新增接触。禁入盒外扩尺寸不等于实物间隙。'
method='三维 HEX8 单元逐体素独立 SIMP，多载荷柔度优化，XYZ 三维密度等值面提取，回读最终 STL 与 P6G 对照。'
summary={k:dict(min_ratio=min(min(q['relative_stiffness'])for q in checks),variables=row['variables'],iterations=row['iterations'],audit=audit,method=method,note=note,record=t,checks=checks,geometry=r,original_mass_g=m0['mass'],candidate_mass_g=m1['mass'])}
save(D/'summary.json',summary)
print(summary[k]['min_ratio'])
