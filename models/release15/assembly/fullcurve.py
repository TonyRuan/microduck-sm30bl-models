from curves import *
k=31 if sys.argv[1]=='right' else 30
sign=1 if k==31 else -1
st=init();st.ready=set(range(1,k))
row=next(r for r in assembled()if r['seq']==k)
row.update(path2(sign,fast));r=st.test(row,.04)
print(k,r,flush=True)
b=probe(st,sign,fast,True)
(D/f'path{k}.json').write_text(json.dumps(dict(keys=fast,gaps=b,step=r),indent=2))
