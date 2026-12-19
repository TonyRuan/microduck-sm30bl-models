from trial import *
if __name__=='__main__':
 js=[(src,src+':'+str(i),w,n,ra,lag,413,1,True,None)for src,ids in [('balance',[1,8,22]),('trainer',[0,7,14])] for i in ids for w,n,ra,lag in [(235,60,1,0),(235,20,1,0),(200,20,1,0),(300,20,1,0),(235,20,1,4),(235,20,.85,4)]]
 with Pool(6)as pool:
  out=[]
  for y in pool.imap(task,js,chunksize=1):
   out.append(y);show(y)
  save('winner.json',out)
