from motion import *
st=Bench()
for arg in sys.argv[1:]:
    p=Path(arg);name=p.stem
    i=st.names.index(name if name in st.names else 'skin/'+name)
    st.replace(i,solid(trimesh.load_mesh(p)))
for row in plan():
    i=row['seq']
    if i in (17,18,19,26,27,28,30,31,32,33,34) and (row.get('d') or row.get('tilt')):
        r=st.test(row,.25)
        print(i,r['peak_mm3'],[(k,round(v['mm3'],5),v['q']) for k,v in r['collisions'].items()][:4],flush=True)
    st.ready.add(i)
