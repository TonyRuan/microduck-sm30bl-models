"""Re-slice paired robot files. Only stats and provenance survive."""
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import collections,json,hashlib,subprocess,sys,time
D=Path(__file__).resolve().parent
P=D.parents[2]/'fit_42'/'print'
def read(f):return json.loads(Path(f).read_text())
def sha(f):return hashlib.sha256(f.read_bytes()).hexdigest()
def write(f,obj):
    p=f.with_suffix('.pending')
    p.write_text(json.dumps(obj,indent=2,ensure_ascii=False)+'\n')
    p.replace(f)
masses=read(D.parents[1]/'biped/mass_table.json')
n=collections.Counter(x['key'] for x in masses if x['sliced'])
if (D/'print_sources/STL').exists():
    P=D/'print_sources'
    mesh=read(D/'source.json')
    audit=mesh
else:
    mesh={x['name']:x for x in read(P/'audit/mesh.json') if x['name'] in n}
    audit={v['name']:v for f in (P/'audit').glob('*_slices.json') for v in read(f)['parts'] if v['name'] in n}
assert set(mesh)==set(n)==set(audit)
joint=[k for k in n if n[k]==10]
ys=['grid35','grid15','lines100']
def main():
    engine=Path(sys.argv[1]).resolve()
    defs=Path(sys.argv[2]).resolve()
    write(D/'provenance.json',{str(path.name if path.name.endswith('.js') else path.relative_to(defs)):sha(path) for path in [engine/'CuraEngine.js',*defs.glob('*/*.def.json')]})
    folder=D/'stats'
    folder.mkdir(exist_ok=True)
    def run(job):
        name,mode=job
        k=mesh[name]
        group=Path(k['file']).parent.name
        assert k['sha256']==sha(P/k['file'])==audit[name]['sha256']
        out=folder/f'{mode}_{name}.json'
        if out.is_file() and read(out)['sha256']==k['sha256']:return
        args=['node',str(D/'slice.mjs'),str(engine),str(defs),group,name,mode]
        t=time.monotonic()
        result=subprocess.run(args,text=True,capture_output=True)
        if result.returncode:
            raise RuntimeError((job,result.stderr[-420:]))
        row=json.loads(result.stdout)
        assert row['sha256']==k['sha256'] and row['mass']>0
        write(out,row)
        print(mode,name,round(row['mass'],4),round(time.monotonic()-t,1),flush=True)
    todo=[(k,s) for s in ys for k in n] + [('trunk','all175'),('F01_fixed_saddle','original')]
    with ThreadPoolExecutor(2) as pool:list(pool.map(run,todo))
if __name__=='__main__':main()
