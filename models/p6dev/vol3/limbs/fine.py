from verify import *
fine={1:.56,2:.54,3:.40,4:.27,'thigh':1.07,'foot':1.41,'shin':1.39}
for n in sys.argv[1:]:
 a=Part(n)
 try:
  t=check(a,tm.load(D/'cad'/f'{n}.stl'),fine[a.k])
  t['sha']=sha(D/'cad'/f'{n}.stl')
  write(D/'fine'/f'{n}.json',t)
 except Exception:traceback.print_exc()
