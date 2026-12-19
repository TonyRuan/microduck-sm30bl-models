from validation import *
if __name__=='__main__':
 for mode in ('nominal','blind','stress'):
  p=here/('runs/'+mode+'.json')
  z=read(p)
  jobs=trials(mode)
  ids=[i for i,t in enumerate(jobs)if t['case']in ('prone','right')]
  with Pool(3)as w:a=w.map(testjob,[jobs[i]for i in ids])
  for i,y in zip(ids,a):z[i]=y
  save(p,z)
