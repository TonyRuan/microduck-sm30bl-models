from trial import *
if __name__=='__main__':
 js=[(src,c,235,60.,1,0,13,inter,True,None) for src,prefix,ids in [('balance','free',[0,1,2,3]),('trainer','coach',[0,3,4])]for c in [prefix+':'+str(i)for i in ids]for inter in [1,2]]
 with Pool(5)as pool:
  out=[]
  for y in pool.imap(task,js,chunksize=1):
   out.append(y);show(y)
  save('long.json',out)
