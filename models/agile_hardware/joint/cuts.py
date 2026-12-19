"""Run the two archived slicer configurations on changed and unmodified joint STLs."""
import os,math,sys,shutil,tempfile,subprocess,json,hashlib
from pathlib import Path
D=Path(__file__).resolve().parent
ROOT=D.parents[1]
WASM=Path(os.environ.get('MICRODUCK_WASM','/tmp/microduck-slicer-cj4j/wasm'))
sha=lambda p:hashlib.sha256(p.read_bytes()).hexdigest()
N=['F01_fixed_saddle','F02_moving_fork','F03_drive_cheek','F04_bearing_cover']
def run(tag,mode):
    name=N[0] if tag.startswith('S') else N[1]
    orig=tag in ('S0','F0')
    sub=D/'study'/tag;sub.mkdir(exist_ok=True)
    src=(ROOT/'fit_42/print/STL/joint' if orig else sub/'print')/(name+'.stl')
    with tempfile.TemporaryDirectory(dir=D/'study') as temp:
        folder=Path(temp)
        if mode=='grid35':
            text=(ROOT/'weight_review/slice/slice.mjs').read_text().replace('path.resolve(pathHere,"../../fit_42/print/STL",category)','pathHere')
        elif mode=='original':
            text=(ROOT/'fit_42/print/audit/slice.mjs').read_text().replace('path.resolve(pathHere, "../STL", category)','pathHere')
        else:raise ValueError(mode)
        (folder/'cut.mjs').write_text(text)
        shutil.copy2(src,folder/src.name)
        command=['node',folder/'cut.mjs',WASM/'package/dist',WASM/'defs','joint',name,mode]
        s=json.loads(subprocess.check_output(command))
        assert s['sha256']==sha(src)
        s['support_g']=sum(v for k,v in s['lengths'].items() if 'SUPPORT' in k)*math.pi*(1.75/2)**2*1.27/1000
        (sub/(mode+'.json')).write_text(json.dumps(s,indent=2)+'\n')
        print(tag,mode,round(s['mass'],4),round(s['support_g'],4),flush=True)
if __name__=='__main__':
    for tag in sys.argv[1:]:
        for mode in ['grid35','original']:run(tag,mode)
