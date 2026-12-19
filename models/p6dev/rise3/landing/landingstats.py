from choose import *
def summarize():
 for k in keys:
  f=Path(k+'_trace.csv')
  if not f.exists():continue
  rows=list(csv.reader(f.open()))
  for ix in dict.fromkeys(s[1]for s in rows):
   x=[v for v in rows if v[1]==ix];a=np.array([[float(v)for v in z[4:]]for z in x]);n=sum(v[3]=='stood'for v in x)
   print(k,ix,len(x),'ok',n,'nom',x[0][3],'head',round(a[:,0].mean()),round(a[:,0].max()),'rise',round(a[:,1].max()),'stop/over',a[:,2:4].max(0),'orient',a[:,6:9].mean(0).round(3),'working',','.join(v[2]for v in x if v[3]!='stood'))
if __name__=='__main__':summarize()
