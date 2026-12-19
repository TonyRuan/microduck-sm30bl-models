from surface import *
from verify import batch
from local_slice import slice_try
for k,ts in [('trunk',[.532,.534])]:
 for t in ts:
  try:make(k,t)
  except:import traceback;traceback.print_exc()
 for t in ts:
  q=here/'trial'/(k+'_%.4f'%t);batch(q,0)
  if not (q/'check0.json').exists() or read(q/'check0.json')['min_ratio']<.951:continue
  for i in [1,2]:batch(q,i)
  if min(read(q/f'check{i}.json')['min_ratio']for i in range(3))>=.95:
   slice_try(q)
   break
