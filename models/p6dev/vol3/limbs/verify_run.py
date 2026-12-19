from verify import *
def run(n):
 a=Part(n)
 ts={1:[.205,.14,.097,.067,.036],2:[.20,.155,.105,.064,.046,.028],3:[.185,.135,.09,.06,.04],4:[.185,.15,.09,.062],'thigh':[.175,.135,.095,.075,.05,.032],'shin':[.155,.113,.08,.055,.034,.020],'foot':[.15,.105,.075,.052,.037]}[a.k]
 iterate(n,ts)
if __name__=='__main__':
 for n in sys.argv[1:]:
  try:
   while not (D/f'fields/{n}.json').exists():time.sleep(2)
   run(n)
  except Exception:traceback.print_exc()
