import json,hashlib,pathlib
def read(path):return json.loads(pathlib.Path(path).read_text())
def sha(path):return hashlib.sha256(pathlib.Path(path).read_bytes()).hexdigest()
for p in ['z1','z17']:
 proj={'xml_hash':sha('../MicroDuck_SM30BL_P1/simulation/balance.xml'),'params_hash':sha(p+'.json'),'short':[],'fixed':[],'random':[]}
 for path in ['sched/jit.json','sched/other.json','sched/seeds.json',f'check{p}/summary.json',f'check{p}/more.json']:
  if pathlib.Path(path).exists():
   for x in read(path):
    if x['profile'].split('_')[0]!=p:continue
    if path.endswith('summary.json'):proj['short'].append(x)
    elif x['lag']>=0:proj['fixed'].append(x)
    else:
     x['seed']=int((x['profile']+'_8775').split('_')[1])
     proj['random'].append(x)
 for k in ['short','fixed','random']:
  print(p,k,len(proj[k]),sum(v['stop']=='time' for v in proj[k]))
 pathlib.Path('validated_'+p+'.json').write_text(json.dumps(proj,indent=2))
