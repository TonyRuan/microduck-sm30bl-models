"""Recompute every trace affected by the added braking ramp, preserve the full original runs."""
from affected import *
import shutil
if __name__=='__main__':
 for suite in ['unseen','range','wide']:
  name=suite+'_new'
  orig=H/('revised' if suite=='wide' else 'out')/name
  out=H/'release'/name;out.mkdir(exist_ok=True,parents=True)
  reuse=[];selected={tag for tag,u in targeted(orig)}
  print(suite,sorted(selected),flush=True)
  with Pool(2)as p:entries=p.map(one,[(a,'new',suite,out)for a in cases(suite) if a['tag']in selected])
  delta={j['tag']:j for j in entries}
  result=[delta.get(j['tag'],j)for j in read(orig/'summary.json')]
  save(out/'summary.json',result)
  save(out/'rerun.json',sorted(selected))
