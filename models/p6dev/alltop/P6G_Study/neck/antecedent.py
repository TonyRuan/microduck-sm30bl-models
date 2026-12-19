"""Rebuild old bolted bridges *before* periodic lattice removal. No writing outside this folder."""
from pathlib import Path
import sys,inspect,json
D=Path(__file__).resolve().parent;P=D.parents[2]
sys.path.insert(0,str(P/'compact_small/skin'))
import rebuild_head_supports as build
module=build.head_finish
orig=inspect.getsource(module.finish)
assert orig.count('field=stock&keep')==1
if sys.argv[1]=='full':
 exec(orig.replace('field=stock&keep','field=stock'),module.__dict__)
build.rebuild(D/'prior'/sys.argv[1])
