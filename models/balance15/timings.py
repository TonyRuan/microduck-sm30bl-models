from challenge import *
def timings():
 src=top.load('full_lite_plain0')[31];jobs=[]
 for shift in [0.,-.35,.35]:
  for period in [.320,.321,.322,.323,.324,.325,.326,.327,.328,.329,.33,.332,.334,.336,.34,.344]:
   w=json.loads(src['ctrl']);w['0']=period;w['6']+=shift
   v=dict(src,ctrl=json.dumps(w))
   for sc in [(1,0),(.85,0),(1,10),(.9,5)]:
    jobs.append((len(jobs)//4,v,sc))
 with mp.Pool(9)as p:
  results=list(p.imap(test,jobs))
 s.write('timings',results)
 for i in range(0,len(jobs),4):
  a=results[i:i+4]
  if min(v['sec']for v in a)<20:continue
  print(i//4,' '.join('%.2f %+.2f %.3f %.2f'%(v['dx'],v['dy'],v['rms'],v['sat'])for v in a))
if __name__=='__main__':timings()
