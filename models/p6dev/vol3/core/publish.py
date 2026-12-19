from progress import *
from surface import raw,good
from scipy.spatial import cKDTree
def summary(k):
 t=choices[k];p=here/'trial'/(k+'_%.4f'%t);spec=read(p/'spec.json')
 check=[read(p/f'check{i}.json')for i in range(3)]
 A=here/'cad'/f'{k}.stl';B=here/'print'/f'{k}.stl';sig=sha(A)
 assert all(a['same_patch_sizes']and a['cad_sha256']==sig for a in check)
 assert sig==spec['cad_sha256']and sha(B)==spec['print_sha256']
 assert spec['max_interface_err']<.001 and spec['entry']<.001
 op=read(here/f'data/{k}.json');r=np.load(here/f'data/{k}.npz')
 ijk=r['inds'][r['active']];d=r['density'][-1];assert len(ijk)==len(d)==op['variables'] and np.ptp(r['density'][0])<1.e-6
 proof={}
 for axis in range(3):
  e=ijk[:,[i for i in range(3)if axis!=i]]
  i,b,c=np.unique(e,axis=0,return_inverse=True,return_counts=True)
  hi=np.zeros(len(c));lo=np.ones(len(c));np.maximum.at(hi,b,d);np.minimum.at(lo,b,d)
  proof['xyz'[axis]]=dict(multicell_columns=int((c>1).sum()),varying_by_005=int(((hi-lo)>.05).sum()),delta_max=float(max(hi-lo)))
 ratio=min(a['min_ratio']for a in check)
 if k=='trunk':
  audit='从中轴开窗前的毛坯恢复 8 个椭圆孔和 4 道横槽。扣除螺钉工具、插头、舵盘、活动叉和驱动板的运动包络。'
  note='内部曲面会增加壁线和支撑用量。保留双髋联动让位，颈端螺钉头承压面需按实物核对。'
 elif k=='rear_tray':
  audit='回到 P4 托架的原始框架，恢复 24 个侧壁桁架窗口及新识别的两处肩部盲穴。保留出线槽、绑带与安装耳。'
  note='后托已含 345 g 静载和后端单边受载。绑带受压、软垫和支撑可达性仍待试装。'
 elif k.endswith('yaw_roll'):
  audit='撤销 P6G 减重孔，回到 P6F 已按无孔毛坯回填过的髋大架。旧六角孔阵列在现有外形中没有可单独恢复的闭合孔，保留运动缺口。'
  note='各自校验六种载荷。内侧凹面、工具通路及线束附近的支撑须逐层复看。'
 else:
  audit='撤销 P6G 减重孔，使用由实心三角坯加工的 P6F 髋桥。早期孔槽追溯为接口、螺钉装入与运动扫掠，未作为减重孔回填。'
  note='保留端口和装配止挡，避开密闭低密度空腔。侧壁与深凹面需检查支撑拆除路径。'
 out=dict(min_ratio=ratio,variables=len(d),iterations=op['iterations'],audit=audit,method='各自由体素独立的三维 HEX8 SIMP，球形滤波，六工况柔度优化，三维等密度面裁切',note=note,
  density_threshold=t,active_fraction=float(r['active'].mean()),total_voxels=len(r['active']),cell_mm=op['dx'],filter_mm=op['radius'],budget=op['fraction'],derivative=op['gradient_check'],density_variation=proof,
  p6g_sha256=sha(refpath(k)),p6f_volume_mm3=float(orig(k).volume),solve_stock_mm3=blank(k).volume,cad_stock_mm3=spec['stock'],p6g_volume_mm3=spec['p6g'],actual_volume_mm3=spec['volume'],mesh_is_single_watertight=spec['watertight'],cad_sha256=sig,print_sha256=sha(B),
  print_transform=spec['print_transform'],print_map_error_mm=cKDTree(tm.load(B).vertices).query(tm.transform_points(tm.load(A).vertices,spec['print_transform']))[0].max(),
  assembly_land_xor_mm3=spec['max_interface_err'],entry_overlap_mm3=spec['entry'],checks=check,
  removed_components_mm3=spec['pieces'])
 src=here.parent/'slices'/sha(B)[:16]/(k+'.json')
 if not src.exists():src=p/'slice.json'
 if src.exists():
  f=read(src);assert f['sha256']==sha(B)
  out['mass_g']=f['mass'];out['prior_mass_g']=read(old.parent/'P6G_FDM/checks/slicing'/(k+'.json'))['mass']
 if k in ['trunk','rear_tray']:
  a=solid(orig(k));d=solid(tm.load(A))
  out.update(added_to_f_mm3=(d-a).volume(),removed_from_f_mm3=(a-d).volume())
  if k=='rear_tray':
   b=solid(tm.Trimesh(**np.load(old/'rear_tray_blank.npz')))
   out.update(material_in_shoulder_mm3=(d-b).volume(),shoulder_restored_mm3=spec['stock']-b.volume())
 print(k,round(100*ratio,3),out['variables'],out.get('mass_g'),round(out['print_map_error_mm'],6),flush=True)
 return out
if __name__=='__main__':
 out={k:summary(k)for k in keys};put(here/'summary.tmp',out);(here/'summary.tmp').replace(here/'summary.json')
