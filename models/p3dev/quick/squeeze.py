"""Small adaptation of balance and damping gains, with primary stress on 0–10 ms jitter."""
from rank import *
def run():
 base=np.array(read(D/'B5.json')['parameters'])
 arr=[]
 for k,h in [(0.021,.0205),(.020,.0210),(.021,.0210),(.020,.0195),(.022,.0205),(.0205,.0215),(.021,.019),(.0195,.0205),(.020,.022),(.01875,.019),(.0215,.021),(.0205,.020)]:
  x=base.copy();x[5]=k;x[19]=h;arr.append(x)
 rows=[]
 with mp.Pool(3,initializer=start) as pool:
  zz=pool.imap(fast,[(x,60.,-10,1.,8775)for x in arr])
  for i,z in enumerate(zz):
   name=f'G{i}';pack(arr[i],name)
   print(name,info(z),flush=True)
   rows.append(dict(name=name,loss=judge(z,60.,-10,1.),x=arr[i],stress=z))
   save(D/'G.json',sorted(rows,key=lambda t:t['loss']))
  good=[a for a in rows if a['stress']['err']<=0 and a['stress']['sec']>=60 and a['stress']['dx']>=5.1]
  good.sort(key=lambda a:a['loss'])
  zz=pool.imap(fast,[(a['x'],26.,lag,ratio,seed) for a in good[:4]for lag,ratio,seed in [(0,1.,8765),(10,1.,8775),(-10,1.,8785)]])
  for row in good[:4]:
   yy=[next(zz)for j in range(3)]
   row['extra']=yy
   print(row['name'],[info(y)for y in yy],flush=True)
  save(D/'G.json',sorted(rows,key=lambda t:t['loss']))
if __name__=='__main__':run()
