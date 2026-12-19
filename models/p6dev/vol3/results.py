from mixed import *
from scipy.spatial import cKDTree
import csv
def summarize():
 rows=[];src=parts()
 assert len(src)==27 and set(src)=={p.stem for p in (F/'print').glob('*.stl')}
 for entry in read(O/'parts.json'):
  k=entry['id'];f=src[k];group=f.parent.parent
  q=group/'print'/f.name;z=read(group/'summary.json')[k];n=entry['n']
  shas=z.get('geometry',{}).get('sha256',{})
  assert sha(f)==z.get('cad_sha256',shas.get('cad'))and sha(q)==z.get('print_sha256',shas.get('print')),k
  a=read(F/'checks/slicing'/(k+'.json'));b=read(D/'slices'/sha(q)[:16]/(k+'.json'))
  assert a['settings']==b['settings'] and sha(F/'print'/f.name)==a['sha256']and sha(q)==b['sha256'] and not b['skips']
  old=original(k); m=tr.load(f);p=tr.load(q)
  assert m.is_volume and p.is_volume and m.is_watertight and p.is_watertight and m.body_count==p.body_count==1 and m.euler_number==p.euler_number and abs(m.volume-p.volume)<.15,k
  T=np.linalg.inv(z['print_transform']) if group.name=='core' else np.asarray(z['print_to_assembly'] if 'print_to_assembly'in z else z['geometry']['print_to_cad'])
  p.apply_transform(T)
  err=max(cKDTree(m.vertices).query(p.vertices)[0].max(),cKDTree(p.vertices).query(m.vertices)[0].max())
  if len(m.faces)!=len(p.faces):
   for a0,b0 in ((m,p),(p,m)):
    for v0 in np.array_split(a0.triangles_center,20):
     err=max(err,tr.proximity.closest_point(b0,v0)[1].max())
   print('surface',k,err,flush=True)
  assert err<.005,(k,err)
  def ready(m):return md.Manifold(md.Mesh64(np.array(m.vertices,order='C'),np.array(m.faces,dtype='uint64',order='C')))
  j=ready(m);h=ready(old);assert j.status()==h.status()==md.Error.NoError
  plus=(j-h).volume();minus=(h-j).volume()
  assert abs((plus-minus)-(m.volume-old.volume))<.01
  dm=(a['mass']-b['mass'])*n;use=k not in leave
  if use:assert dm>0 and z['min_ratio']>=.95,k
  d={it:entry[it]for it in ['id','group','name','n']}
  d.update({it:z[it]for it in ['variables','iterations','audit','method','note','min_ratio']})
  d.update(old=a['mass'],trial=b['mass'],delta=dm,selected=use,reason=leave.get(k,'同参数切片减重，静刚度达到筛选值。'),sha=sha(q),cad=sha(f),chosen=b['mass']if use else a['mass'],added=plus,removed=minus,err=err,profile=b['profile'],total=b['total_g'],layers=b['layers'])
  print(k,round(plus,1),round(minus,1),round(dm,2),round(err,6),flush=True)
  rows.append(d)
 assert sum(d['n']for d in rows)==83
 out={val:sum(d[val]*d['n']for d in rows)for val in ['old','trial','chosen']}
 out.update(variables=sum(d['variables']for d in rows),count=sum(d['selected']for d in rows),replaced=sum(d['n']for d in rows if d['selected']),worst=min(d['min_ratio']for d in rows if d['selected']),max_err=float(max(d['err']for d in rows)))
 save(D/'results.json',dict(summary=out,parts=rows))
 print(out,flush=True)
 with open(D/'逐件审计.csv','w',encoding='utf-8-sig')as fp:
  v=csv.writer(fp);v.writerow(['编号','名称','数量','试配取舍','独立密度变量','迭代次数','基准单重 g','候选单重 g','相对 P6G 最低刚度 %','P6G 外增材 mm³','P6G 内去料 mm³','按装机数量节省 g','按取舍节省 g','来源与避让','取舍理由','备注','切片方案','候选打印 SHA256'])
  for d in rows:v.writerow([d['id'],d['name'],d['n'],'采用候选' if d['selected'] else '保留 P6G',d['variables'],d['iterations'],*[round(x,4)for x in (d['old'],d['trial'],d['min_ratio']*100,d['added'],d['removed'],d['delta'],d['delta']*d['selected'])],d['audit'],d['reason'],d['note'],d['profile'],d['sha']])
if __name__=='__main__':summarize()
