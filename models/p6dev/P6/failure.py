from evaluate import *
if __name__=='__main__':
 job=next(x for x in trials('blind')if x['tag']=='back1')
 job.update(tag='challenge',seat=True,tuned=True)
 a=run(job,D/'failed');assert not a['getup']
 print(a['g'],a['mu'],a['lag'],a['ratio'])
