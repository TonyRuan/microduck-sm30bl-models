from pathlib import Path
import sys
root=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(root))
from cad import *
if __name__=='__main__':
 g=Guard(root/'simulation/seat.xml')
 for x in sys.argv[1:]:check(g,Path(x))
