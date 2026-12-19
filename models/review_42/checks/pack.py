"""Verify consistency of printable masters, standalone pilot and release archives."""
from pathlib import Path
import re,hashlib,json,sys,subprocess,tempfile,zipfile
R=Path(__file__).resolve().parents[1]
def read(p):return json.loads(p.read_text())
def digest(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def check_links(p):
    for item in re.findall(r'\]\(([^)]+)\)',p.read_text()):
        if '://' not in item and not item.startswith('#'):
            assert (p.parent/item.split('#')[0]).exists(),[p,item]
P=R/'print';T=R/'training';F=R/'first_fit'
a=read(P/'audit/mesh.json')
out=R/'delivery'
out.mkdir(exist_ok=True)
assert len(list(F.rglob("*.stl")))==9 and len(list((P/'STL').rglob("*.stl")))==30
for m in F.rglob("*.stl"):
    matching=list(P.rglob(m.name))
    assert len(matching)==1 and digest(m)==digest(matching[0])
for i in a:
    assert digest(P/i['file'])==i['sha256']
    if i['file'].startswith('STL/'):
        assert digest(T/'model/assets'/Path(i['file']).name)==i['source_mesh_sha256']
for p in (P/'README.md',T/'README.md',F/'README.md',R/'servo/README.md',R/'stiffness/README.md'):check_links(p)
print(len(a),'STLs checked',flush=True)
files=[]
for src,base in ((F,'SM30BL_left_ankle_pilot'),(T,'SM30BL_RL_pilot')):
    dest=out/(base+'.zip')
    with zipfile.ZipFile(dest,'w',compression=zipfile.ZIP_DEFLATED,compresslevel=5) as z:
        for p in sorted(src.rglob('*')):
            if not p.is_file() or '__pycache__' in p.parts or p.name.startswith('.'):continue
            z.write(p,Path(base)/p.relative_to(src))
    with zipfile.ZipFile(dest) as z:
        assert z.testzip() is None
        print(base,len(z.namelist()),dest.stat().st_size,flush=True)
        with tempfile.TemporaryDirectory() as tmp:
            z.extractall(tmp)
            folder=Path(tmp)/base
            check_links(folder/'README.md')
            if src==T:
                subprocess.run([sys.executable,'validate_package.py'],cwd=folder,check=True)
                subprocess.run([sys.executable,'-m','control.rl.contract','--out','results/contract_smoke.json'],cwd=folder,check=True)
    files.append(f'{digest(dest)}  {dest.name}')
(out/'SHA256SUMS.txt').write_text('\n'.join(files)+'\n')
