from trial import *
if __name__=='__main__':
 js=[(src,c,w,12.,ra,lag,42,inter,True,None)for src,prefix,ids in [('balance','free',[0,1,2,3]),('trainer','coach',[0,3])]for c in [prefix+':'+str(i)for i in ids]for inter in [1,2]for w,ra,lag in [(200,1,0),(230,1,0),(240,1,0),(300,1,0),(235,.9,0),(235,1,3),(235,.85,5)]]
 with Pool(6)as pool:
  out=[]
  for y in pool.imap(task,js,chunksize=1):
   out.append(y);show(y)
  save('cross.json',out)
