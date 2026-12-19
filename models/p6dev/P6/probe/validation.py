from seat import *
from evaluate import trials
def testjob(job):
 a=run(dict(**job,seat=True,tuned=True),here/'runs' if 'g' not in job else None)
 print(job.get('tag',job['case']),a['getup'],a['aborted'],a['settle'],round(a['rise']['stop_Nm'],3),round(a['rise']['max_deg'],3),a['walk_m'],flush=True)
 return a
if __name__=='__main__':
 mode=sys.argv[1]
 with Pool(4)as p:z=p.map(testjob,trials(mode),chunksize=1)
 save(here/('runs/'+mode+'.json'),z)
