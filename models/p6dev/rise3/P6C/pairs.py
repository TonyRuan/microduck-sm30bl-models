"""Ablation only on triggered attempts. Untouched attempts are identical by construction."""
from run import *
def alt(suite):
 rows=read(H/'out'/(suite+'_new')/'summary.json')
 used={k['tag']for k in rows if k['retries']};out=H/'out'/(suite+'_single')
 jobs=[(a,'single',suite,out)for a in cases(suite) if a['tag']in used]
 if jobs:
  with Pool(3)as p:rows=list(p.imap(one,jobs))
  save(out/'summary.json',rows)
if __name__=='__main__':alt(sys.argv[1])
