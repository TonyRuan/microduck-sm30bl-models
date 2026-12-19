"""Assemble hardware deltas, reports, and independent training scenes from the workspace."""
import zipfile,hashlib,re,tempfile,subprocess,sys
from pathlib import Path
D=Path(__file__).resolve().parent
pack=D/'SM30BL_Function15.zip'
def include(p):
    a=p.as_posix()
    if p.name.startswith('.') or '__pycache__' in a or p.suffix in ('.zip','.pyc','.log','.bak'):return False
    if a.startswith('portable/'):return True
    if p.suffix in ('.xml','.npz'):return False
    if a.startswith('gear/rejected/'):return a.endswith('reach.json')
    if a.startswith('knee/sim/'):return p.suffix in ('.py','.csv') or p.name=='derated.json'
    if a in ('gear/opt.py','gear/search.py','probe.py','survey.py','gear/route.py','bundle.py'):return False
    return True
paths=sorted(p.relative_to(D)for p in D.rglob('*')if p.is_file() and include(p.relative_to(D)))
with zipfile.ZipFile(pack,'w',zipfile.ZIP_DEFLATED,compresslevel=5) as z:
    records=''
    for f in paths:
        data=(D/f).read_bytes()
        z.writestr('SM30BL_Function15/'+f.as_posix(),data)
        records+=hashlib.sha256(data).hexdigest()+'  '+f.as_posix()+'\n'
    z.writestr('SM30BL_Function15/SHA256SUMS',records)
with tempfile.TemporaryDirectory()as t,zipfile.ZipFile(pack)as z:
    assert z.testzip() is None
    z.extractall(t)
    out=Path(t)/'SM30BL_Function15'
    for p in paths:assert (out/p).read_bytes()==(D/p).read_bytes()
    for p in out.rglob('*.md'):
        for link in re.findall(r'\]\(([^)]+)\)',p.read_text()):
            if not link.startswith(('https:', 'http:','#')) and not (p.parent/link).exists():print('missing link',p.name,link,flush=True)
    print(pack,pack.stat().st_size,len(paths),flush=True)
    subprocess.run([sys.executable,'-B',str(out/'portable/duck_env.py')],check=True,cwd=t)
    subprocess.run([sys.executable,'-B',str(out/'portable/compare.py')],check=True,cwd=t)
