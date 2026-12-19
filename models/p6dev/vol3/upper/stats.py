from select_u import *
SA=U.parents[1]/'shell_audit'
def var(q):
 v=q['xyz'];ids=~q['fixed']; z=q['rho'][-1,ids];ans={}
 for j,c in enumerate('xyz'):
  _,a=np.unique(np.delete(v[ids],j,axis=1),axis=0,return_inverse=True)
  a=a.ravel()
  hi=np.zeros(len(a));lo=np.ones(len(a))
  np.maximum.at(hi,a,z);np.minimum.at(lo,a,z)
  ans[c]=dict(multicell_columns=int((np.bincount(a)>1).sum()),varying_by_005=int((hi-lo>.05).sum()),delta_max=float((hi-lo).max()))
 return ans
def stats():
 out={}
 for k,t in tags.items():
  key=k if len(k)>1 else 'head_'+k
  p=U/f't{t}'
  d=read(OUT/f'trace{k}.json');q=np.load(OUT/f'field{k}.npz');m=read(p/f'{key}.json')
  assert d['n']==(~q['fixed']).sum() and len(d['trace'])==51
  if k in ('L','R'):
   vals={str(dx):(np.array(read(SA/f'baseline/test{k}_{dx}.json')['q'])/read(p/f'test{k}_{dx}.json')['q']).tolist() for dx in [1.,.8]}
   audit='恢复原生顶窗、上喙栅孔、早期长槽与两处浅凹。可在前后两个空腔向内增厚，给转轴、控制板和地面接触区留位。'
   if k=='L':audit+='修复左后壳镜像过切，排除嘴部舵机让位区后重新求解。'
   note='核验边缘、接缝、布线和拆支撑。原接地候选点共 '+str(m['contact'])+' 个，最大表面偏差 '+format(m['max_contact_displacement'],'.5f')+' mm。静刚度没有覆盖冲击。'
  else:
   a=read(p/f'stiff{k}.json');vals={str(dx):v for dx,v in zip(grids[k],a['test'])}
   vals[str(finer[k])]=read(p/f'fine{k}.json')['ratios']
   audit={'head_carrier':'回到撤销周期槽和轮廓限制的三维毛坯，保留工具通道和安装台。','head_pitch_yaw':'撤回历史减重形状，以相邻桥的实际偏航扫掠包络重新限界。','head_yaw_roll':'回到去除早期开口的扩展毛坯，恢复舵机、喙与相邻桥的运动避让。'}.get(k,'回填两条边筋之间约 1.05 mm 深的通长凹槽，允许腹板与边筋之间重新分配材料。')
   note='对六种载荷的线性组合找最弱方向。' + ('原杆已很薄，细槽内侧与层间可靠性待验证。' if k.startswith('neck')else '需核验旋转净距、紧固与实际线束。')
  assert sha(p/f'cad/{key}.stl')==sha(U/f'cad/{key}.stl')
  out[key]=dict(min_ratio=min(map(min,vals.values())),variables=d['n'],iterations=len(d['trace']),audit=audit,method='三维独立体素 SIMP，三维滤波，六工况，连续密度等值面与精确接口布尔裁切',note=note,total_voxels=len(q['xyz']),cell_mm=d['spec'].get('dx',1.),filter_mm=d['radius'],derivative=dict(relative_error=d['fd_rel_error']),density_variation=var(q),cad_sha256=sha(U/f'cad/{key}.stl'),print_sha256=sha(U/f'print/{key}.stl'),print_to_assembly=m['print_to_assembly'],geometry=m,ratios=vals,tag=t)
  print(key,d['n'],round(out[key]['min_ratio'],4))
 (U/'summary.json').write_text(json.dumps(out,ensure_ascii=False,indent=1))
if __name__=='__main__':stats()
