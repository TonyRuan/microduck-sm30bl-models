from design import *
import shutil
r={}
for k,tag,hs in [(1,'m24',[.76,.64,.56]),(2,'m24',[.72,.62,.54]),(3,'34',[.52,.45,.40]),(4,'34',[.36])]:
 a=keys[k];trial=D/'trials'/tag
 exp=read((D/'mixed' if k<3 else D)/f'{k}.json')
 q=read(trial/f'{k}.json')
 arr=[read(D/f'test{k}_{h}.json')[tag]for h in hs]
 assert all(v['candidate_nodes_hash']==v['baseline_nodes_hash']for v in arr)
 best=min(min(v['mixed'])for v in arr)
 r[a]=dict(tag=tag,method='grouped FE SIMP, generalized compliance' if k<=2 else 'grouped FE SIMP',restored=k<=2,min_ratio=best,grids_mm=hs,ratios=[min(v['mixed'])for v in arr],cases=exp['cases'],iterations=exp['iter'],variables=exp['variables'],fd_error=exp['fd_error'],**{x:y for x,y in q.items()if x!='tag'})
 (D/'print').mkdir(exist_ok=True)
 shutil.copyfile(trial/'print'/(a+'.stl'),D/'print'/(a+'.stl'))
 print(k,best)
(D/'summary.json').write_text(json.dumps(r,indent=1))
