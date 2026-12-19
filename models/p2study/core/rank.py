from explore import *
def load(n):return [{k:(json.loads(v) if k=='param' else float(v))for k,v in j.items()}for j in csv.DictReader((BASE/(n+'.csv')).open())]
def show(l,keys='dx dy rms sat p99 ak99 kn99 ar kr hr roll lift swings slip'):
 print(keys)
 for i in l:print(' '.join(str(round(i[k],3))for k in keys.split()),{k:(v if k!='ctrl' else 'params') for k,v in i['param'].items()if v})
if __name__=='__main__':
 x=load(sys.argv[1])
 good=[i for i in x if i['sec']>=4 and i['err']<=0 and i['dx']>=.18 and i['lift']>=2.0]
 print(len(good),len(x))
 show(sorted(good,key=lambda i:i['sat']+5*i['p99'])[:10])
 if sys.argv[1]=='screen':show([i for i in good if any(k in i['param']for k in ['inset','short','narrow','shin_in','ankle_shift'])][::2])
