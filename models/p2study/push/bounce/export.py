from pathlib import Path
import shutil,sys
D=Path(__file__).resolve().parent
P=D/'report';P.mkdir(exist_ok=True)
s=(D/'bounce.py').read_text().split('sys.path.insert')[0]+'''import mujoco as mj
S=D
G=9.80665
CAP=G*.1
DEG=np.pi/180
NOLOAD=73*2*np.pi/60
B10=D/'b10.xml'
'''
s+='def build('+ (D/'bounce.py').read_text().split('def build(')[1].split("if __name__")[0]
s+='def profile('+ (D.parent/'pulse.py').read_text().split('def profile(')[1].split('def search')[0]
s+='def pulse('+ (D/'optimize.py').read_text().split('def pulse(')[1].split('def opt(')[0]
s+='import argparse\ndef locked('+(D/'assess.py').read_text().split('def locked(')[1].split("if __name__")[0]
s+="""
if __name__=='__main__':
 p=argparse.ArgumentParser()
 p.add_argument('--xml',required=True,type=Path)
 p.add_argument('--quick',action='store_true')
 p.add_argument('--export',type=Path,help='Optional generated MJCF with absolute asset paths')
 a=p.parse_args()
 if a.export:build(a.xml,3000.,3.,19.,filename=a.export)
 verify('k30',a.xml,out='repeat',alltests=not a.quick)
"""
(P/'replay.py').write_text(s)
for k in ['k30.npz','k30_summary.json']:shutil.copyfile(D/k,P/k)
shutil.copyfile(D.parent/'report/bounds.json',P/'bounds.json')
