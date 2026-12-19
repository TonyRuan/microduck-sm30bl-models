"""Regenerate C-profile CAD, check both orientations, evaluate the left rail on two grid pitches."""
from models import *
from screen import test
from bolts import collect
from shutil import copy2
if __name__=='__main__':
 dst=D/'work';master=D.parent
 assert p==read(master/'profile.json')
 output(dst)
 for row in read(master/'print_mass.json'):
  k=row['key']
  for sub in ('cad','print'):
   file=dst/sub/f'{k}.stl'
   assert sha(file)==row[f'{sub}_sha256'],file
   assert sha(master/sub/file.name)==row[f'{sub}_sha256']
 copy2(master/'print_mass.json',dst/'print_mass.json')
 collect(dst)
 for s in 'LR':assert sha(dst/f'bolts_{s}.stl')==sha(master/'cad'/f'bolts_{s}.stl')
 print('Geometry hashes match.',flush=True)
 if '--fea' in sys.argv:
  for dx in [2.2,1.65]:
   test(dst,dx)
   file=f'screen_{dx}.json';old=read(master/'checks'/file);new=read(dst/file)
   assert np.allclose(old['travel_mm_per_N'],new['travel_mm_per_N'],rtol=1.e-5)
