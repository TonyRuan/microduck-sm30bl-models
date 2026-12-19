from engine import *
audits={
1:'恢复至 compact_small 原固定座，撤销两侧旧减重孔及 P6G 的替代开窗。两侧螺母窝、舵机耳孔和副轴轴承面保留。',
2:'恢复 fit_42 活动叉 6×9 mm 底端减重槽。上梁方窗兼有头部偏航横滚桥让位，试填产生 22.85 mm³ 重叠，故保留该窗和装入缺口并从头重算。',
3:'沿 compact_small 原驱动板核实中心锁紧孔、四个舵盘孔和两个嵌件螺钉孔，七孔都有功能。开放螺钉区之间和外缘的非配合体素。',
4:'沿 compact_small 原压盖核实两端沉孔和中央轴承开口。保持压圈、螺钉座及接触带，允许周缘厚度变化。',
'thigh':'回到含止挡的大腿底板，恢复 P6G 三处开窗。官方轮廓仅用于外周，原孔未直接继承。保留插头槽与副轴检查孔，保护限位楔和紧固面。',
'shin':'从 P3 的 m27_x0 毛坯重建，撤销 P6G 两处减重窗，放开板厚和前后传力腹板。保留两端各四个螺孔、沉孔和工具通道。',
'foot':'从 P2 的 m0 脚板起算。48 点外轮廓没有沿用旧壳孔。保留四个紧固孔、斜跟及 50 个着地点，P6G 本身未采用此前试切的两窗版。'}
notes={
1:'独立求解后，外形提取取左右镜像密度较大值。需复核铜件、螺母和线束实装净距。',
2:'两方向 84° 裸叉的舵机进给与回正路径已核。裸叉与 F01 最小采样间隙约 0.179 mm，需实物试配。',
3:'舵盘直接传力。非紧固区局部减薄，未计螺钉预紧、层间开裂和长时循环。',
4:'压盖仅厚 1.7 mm，局部凹陷的收益过小，建议保持 P6G 原件。',
'thigh':'含五处外板侧压工况。连接板与边缘有局部窄带，需试印并检查细小开口。',
'shin':'膝端及踝端传力，另含两组单孔偏载。侧面曲率与支撑拆除需检查。',
'foot':'额外复核双点前掌、后跟和三轴力偶。切片增重，建议沿用 P6G 原板。'}
def density(d):
 q=d['inds'][d['active']];a=d['rho'][-1]
 out={}
 for axis,k in enumerate('xyz'):
  _,i,N=np.unique(np.delete(q,axis,1),axis=0,return_inverse=True,return_counts=True);i=i.ravel()
  low=np.ones(len(N));high=np.zeros(len(N))
  np.minimum.at(low,i,a);np.maximum.at(high,i,a)
  out[k]=dict(multicell_columns=int((N>1).sum()),varying_by_005=int(((high-low)>.05).sum()),delta_max=float(max(high-low)))
 return out
def assemble(n):
 a=Part(n);k=a.k;r=read(D/'selected'/f'{n}.json');info=read(D/'fields'/f'{n}.json')
 field=np.load(D/'fields'/f'{n}.npz')
 cad=D/f'cad/{n}.stl';pr=D/f'print/{n}.stl';m=tm.load(cad);mp=tm.load(pr)
 assert all(z.is_volume and z.is_watertight and z.body_count==1 for z in (m,mp))
 tests=r['tests'][:]
 if len(tests)<3:
  q=read(D/f'fine/{n}.json');assert q['sha']==sha(cad);tests.append(q)
 assert len(tests)==3 and all(not t['old_omitted']and not t['new_omitted'] for t in tests)
 assert info['variables']==field['rho'].shape[1] and np.ptp(field['rho'][0])<1e-6
 bc=[j['bc_hash']for j in tests]
 assert len(set(bc))==3
 T=a.print_T@a.mat
 mt=m.copy().apply_transform(T)
 err=max(cKDTree(mt.vertices).query(mp.vertices)[0].max(),cKDTree(mp.vertices).query(mt.vertices)[0].max())
 assert err<.0001
 final=solid(m.copy().apply_transform(a.mat));orig=solid(a.old);stock=solid(a.stock)
 extra={}
 if a.k=='foot':
  gt=tm.proximity.closest_point(m.copy().apply_transform(a.mat),a.contacts)[1]
  old=tm.proximity.closest_point(a.old,a.contacts)[1]
  extra.update(n_contacts=len(gt),max_surface_distance_change_mm=max(abs(gt-old)))
  assert max(abs(gt-old))<.0001
 elif a.k=='thigh':
  # Compare stock and final in zone containing the hard stop and internal beam.
  protect=md.Manifold.cube([180,125,220]).translate([-100,-21,0])
  extra.update(loss_inner_below_y104_mm3=((stock-final)^protect).volume())
  assert extra['loss_inner_below_y104_mm3']<.001
 m0=tm.load(P/'topo/strong/P6F_Sim/P6/simulation'/a.info['file'])
 result=dict(min_ratio=min(q['min_ratio'] for q in tests),variables=info['variables'],iterations=info['iterations'],audit=audits[k],method='独立三维 HEX8 实体单元 SIMP、三维锥权滤波、OC，'+('广义柔度组合' if a.joint else '多工况相对柔度')+'，Marching Cubes 等值面裁切',note=notes[k],density_threshold=r['threshold'],active_fraction=info['variables']/info['all_cells'],total_voxels=info['all_cells'],cell_mm=info['dx'],filter_mm=info['radius'],budget=info['frac'],derivative=dict(relative_error=info['fd_error']),density_variation=density(field),p6g_sha256=sha(a.src),p6f_volume_mm3=m0.volume,solve_stock_mm3=a.stock.volume,cad_stock_mm3=a.stock.volume,p6g_volume_mm3=a.old.volume,actual_volume_mm3=m.volume,mesh_is_single_watertight=True,cad_sha256=sha(cad),print_sha256=sha(pr),print_transform=T,print_to_assembly=np.linalg.inv(T),max_vertex_error_mm=err,stock_source=str(a.stock_file.relative_to(P.parent)),stock_sha=sha(a.stock_file),restored_mm3=(stock-orig).volume(),restored_in_final_mm3=(final-orig).volume(),removed_from_old_mm3=(orig-final).volume(),outside_stock_mm3=(final-stock).volume(),grids_mm=[q['dx']for q in tests],cases=info['cases'],checks=tests,**extra)
 if k==1 and (D/'opposite.json').exists():
  result['opposite']=read(D/'opposite.json')
  result['min_ratio']=min(result['min_ratio'],result['opposite']['min_ratio'])
 print(n,'var',result['variables'],'min',round(result['min_ratio'],5),'error',round(err,8),'outside',round(result['outside_stock_mm3'],6),extra,flush=True)
 return result
if __name__=='__main__':
 results={n:assemble(n) for n in names};write(D/'summary.json',results)
