from verify import *
from subprocess import run
def cost(path):
 k=path.stem;q=read(L/'P6G_FDM/checks/slicing'/(k+'.json'));n=D/'spool'/(sha(path)[:16]+'.json');base=Path('/tmp/microduck-slicer-cj4j/wasm')
 if not n.exists():
  r=run(['node',str(D.parent/'work/slice.mjs'),str(base/'package/dist'),str(base/'defs'),'frame',k,q['profile'],str(path.parent)],capture_output=True,text=True,check=True)
  v=json.loads(r.stdout)
  assert v['settings']==q['settings'] and v['sha256']==sha(path)
  write(n,v)
 return read(n)['mass'],q['mass']
def probe(n,ts):
 c=Candidate(n)
 for t in ts:
  try:
   v=evaluate(c,t,0)
   f=D/'tests'/str(round(t*1000))/'print'/f'{n}.stl'
   g,o=cost(f)
   print('NET',n,t,round(g,3),round(o-g,3),flush=True)
  except Exception:traceback.print_exc()
if __name__=='__main__':
 probe("left_shin",[.285,.39,.48,.55,.63])
 probe("left_foot",[.28,.385,.47,.55,.62])
