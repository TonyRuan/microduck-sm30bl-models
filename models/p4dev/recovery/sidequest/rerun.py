from beam import *
out=ROOT.parent/'deliver_v2/results'
def compute(item):
 group,cfg=item
 return verify((group,{**cfg,'xml':base}))
if __name__=='__main__':
 prior=json.load(open(ROOT.parent/'deliver/results/tests.json'))
 jobs=list(tasks(out,True))
 with Pool(3)as pool:
  rerun=iter(pool.map(compute,[(g,cfg)for g,cfg in jobs if cfg['case']=='back']))
  trials=[next(rerun) if case['case']=='back' else case for case in prior['trials']]
 table={}
 for name in dict.fromkeys(c['group']for c in trials):
  items=[v for v in trials if v['group']==name]
  table[name]=dict(tests=len(items),stood=sum(z['stance_last_second']for z in items),in_envelope=sum(z['returned_inside_envelope']for z in items))
 prior['meta']['sha256']['opts.json']=hashlib.sha256((ROOT/'opts.json').read_bytes()).hexdigest()
 save(out/'tests.json',dict(meta=prior['meta'],summary=table,trials=trials));print(table)
