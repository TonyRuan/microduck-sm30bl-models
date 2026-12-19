"""Generate temporary render manifests; mesh paths are project-root relative."""
import argparse,json
from pathlib import Path
from reference import ROOT, OUT, native_items, bounds
if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('model',choices=['native','old','compact_small']);parser.add_argument('output',type=Path)
    args=parser.parse_args()
    if args.model=='native': items=native_items()
    else:
        path={'old':ROOT/'outputs/assembly/parts.json','compact_small':OUT/'assembly/parts.json'}[args.model]
        items=json.loads(path.read_text())
    args.output.write_text(json.dumps(dict(items=items,bounds_mm=bounds(items).tolist())))
