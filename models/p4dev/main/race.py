from trial import *
if __name__=='__main__':
 js=[(src,c,235,20.,1,0,13,inter,start,None)for src,prefix in [('balance','free'),('trainer','coach')]for c in ['p3']+[prefix+':'+str(i)for i in range(5)]for inter,start in [(1,False),(1,True),(2,True)]]
 with Pool(6)as pool:
  out=[]
  for y in pool.imap(task,js,chunksize=1):
   out.append(y);show(y)
  save('race.json',out)
