from trial import *
if __name__=='__main__':
 js=[]
 for src,prefix,ids in [('balance','frees',[33,24,27,8]),('trainer','coachs',[38,22,32])]:
  ps=read(prefix+'.rank.json');cs=[]
  for ix in ids:
   for a in [1,.96,.92,.88,.84,.80,.76]:
    c={**ps[ix],'response':a};cs.append(c)
    js.append((src,src+':'+str(len(cs)-1),235,34.,1,0,13,1,True,None))
  save(src+'.rank.json',cs)
 with Pool(6)as pool:
  out=[]
  for y in pool.imap(task,js,chunksize=1):
   out.append(y);show(y);save('refine.json',out)
