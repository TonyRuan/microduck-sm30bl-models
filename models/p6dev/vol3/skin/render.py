from pathlib import Path
import sys
D=Path(__file__).resolve().parent
text=(D.parents[1]/'alltop/gallery.py').read_text()
import numpy as np
import trimesh as tm
exec(text[:text.index('sys.path.insert')]+text[text.index('def color'):text.index('def load')]+text[text.index('def unit'):text.index('from sync import')]+text[text.index('def item'):text.index('def renderall')])
for name in sys.argv[1:]:
 k,_,t=name.partition(':')
 folder=D if not t else D/'trials'/t
 axis=[.35,-.28,1]if k=='lower_bill' else [.18,-.41,1]if k=='face' else [-.28,1.,.85]
 item(folder/('print' if k=='face'else 'cad')/(k+'.stl'),axis,'#4ca08e',D/(k+t+'.jpg'))
