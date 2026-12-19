from verify import *
for n in sys.argv[1:]:
 if not(D/f'fields/{n}.npz').exists():continue
 try:
  c=Candidate(n)
  t={1:.205,2:.20,3:.185,4:.185,'thigh':.175,'shin':.155,'foot':.15}[c.a.k]
  info=evaluate(c,t,0)
  select(n,t)
 except Exception:traceback.print_exc()
