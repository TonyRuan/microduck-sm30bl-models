from pathlib import Path
import shutil,sys,hashlib,os
here=Path(__file__).resolve().parent
src=here/'P6C';root=here.parent/'P6C'
sys.path.insert(0,str(src))
from report import suites,read,save,aggregate
def take(a,b=None):
 f=src/a if not Path(a).is_absolute() else Path(a)
 p=root/(b or f.relative_to(src))
 if f.is_dir():
  shutil.copytree(f,p,dirs_exist_ok=True,ignore=shutil.ignore_patterns('*.pyc','.DS_Store','__pycache__','*.so','*.tmp'))
 else:
  p.parent.mkdir(exist_ok=True,parents=True);shutil.copyfile(f,p)
def basics():
 for a in '''P6 rl train video checks run.py report.py check_commands.py base.py brace.py brace.npz brake.py brake.npz recovery.py reproduce.py utils.py sweep.py evol.py fine.py extra.py pickextra.py trim.py quick.py resfit.py retryfit.py
 evol.npz evol.log fine.npz fine.log extra.npz extra.log extra_ranks.npz extra_rank.log resfit.npz resfit.log data/control.npz data/landing.npz data/roll.npz data/slow.npy data/verified_controls.json data/freeze.txt data/rechecked.json'''.split():take(a)
 take(src.parent/'landing/landing_development.csv','train/landing/development.csv')
 take(src.parents[1]/'rise2/P6R/data/results.csv','data/prior.csv')
 take('study.log','train/brake/edge.txt')
 take('short.log','train/press/offsets.txt')
 take('again.log','train/press/timing.txt')
 take('parity.py')
 take('data/replay.json')
def outputs():
 clips=dict(fresh_new=['prone0','fb5','fb7'],fresh_old=['prone0'],fresh_single=['fb5','fb7'],stalls_single=['ff2','right0'],stalls_new=['ff2','right0'],old64_old=['fb1','fl3'],old64_new=['fb1','fl3'],range_new=['fl3'],unseen_new=['prone7'],blind_old=['ff4'],blind_new=['ff4'])
 for mode in suites+('old64_old',):
  srcdir=src/('revised' if mode=='wide_new'else 'out')/mode
  dst=Path('out')/mode
  replace=src/'release'/mode
  folder=replace if (replace/'summary.json').exists()else srcdir
  if mode=='old64_old':
   rows=[read(srcdir/(tag+'.json'))for tag in clips[mode]]
   (root/dst).mkdir(exist_ok=True,parents=True);save(root/dst/'summary.json',rows)
  else:
   rows=read(folder/'summary.json')
   take(folder/'summary.json',dst/'summary.json')
  for j in rows:
   tag=j['tag']
   origin=replace if (replace/(tag+'.json')).is_file() else srcdir
   for ext in ['.json','_cad.json']+(['.npz']if mode=='nominal_new'or tag in clips.get(mode,[])else []):
    take(origin/(tag+ext),dst/(tag+ext))
 aggregate(root)
if __name__=='__main__':
 if 'basics'in sys.argv:basics()
 if 'outputs'in sys.argv:outputs()
