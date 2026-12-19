"""Reapply the same two mesh-resolution screening tests to the cut fork."""
from pathlib import Path
import json,sys
HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(HERE.parents[1]/'compact_small/joint'))
import stiffness

def main():
    baseline=json.loads((stiffness.OUT/'fork_stiffness.json').read_text())
    stiffness.OUT=HERE
    data=dict(method=baseline['method'],refined_before=baseline['meshes'][-1],meshes=[stiffness.test(h) for h in [1.7,1.2]])
    (HERE/'rigidity.json').write_text(json.dumps(data,indent=2)+'\n')

if __name__=="__main__":main()
