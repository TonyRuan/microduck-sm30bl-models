from batch import *
from breed import ids
if __name__=='__main__':
 z=read(D/'fair.json');assert max(v['gen']for v in z)==11
 jobs=[]
 for key in ['balance','b10']:
  st=[]
  for t in sorted([v for v in z if v['name']==key and v['gen']==11],key=lambda a:a['loss']):
   if t['u'] in st:continue
   st.append(t['u']);nm='trial_'+key+str(len(st));u=read(S/'tuned.json');u=dict(parameters=u['parameters'],source='paired screening 12 x 35')
   for j,x in zip(ids,t['u']):u['parameters'][j]=x
   save(D/(nm+'.json'),u)
   jobs.append((key,nm,2,20,1.,0,.75,0.,0.,8765,False))
   if len(st)>=8:break
 batch(jobs,'fair_tests',5)
