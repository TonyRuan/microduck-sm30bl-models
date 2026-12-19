from screen import *
def do(tags):
 init()
 for j in range(len(J)):
  m,d,p=candidates(j);g=classify(d)
  for case in tags.split(','):
   if case=='base':x=old
   elif case=='flex':
    paths=[['ka0','a0'],['f1','a1'],['a2','f2'],['ka3','a3']][g]
    case=next(s for s in paths if Path(s+'.npy').exists())
    x=np.load(case+'.npy')
   elif case=='f2':
    if g!=2:continue
    x=np.load(case+'.npy')
   else:x=np.load(case+'.npy')
   res,q=sim((m,d,p),x)
   resid=abs(res['up'][2]-.354)
   print(case,j,g,int(res['ready']),np.round([res[k]for k in ('stop','speed','head5','cad')],2),flush=True)
   np.save(case+'_q'+str(j),q[:,:22])
   save(B/(case+'_stat'+str(j)+'.json'),res)
if __name__=='__main__':do(sys.argv[1])
