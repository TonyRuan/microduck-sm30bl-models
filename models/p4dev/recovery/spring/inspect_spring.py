"""Offline inter-link CAD audit. No physical spring solid is included."""
from pathlib import Path
import sys,argparse,json
sys.dont_write_bytecode=True
D=Path(__file__).resolve().parent
PACK=D.parent if (D.parent/'geom/cadcheck.py').exists() else D.parents[1]/'MicroDuck_SM30BL_P4'
sys.path.insert(0,str(PACK/'geom'))
from cadcheck import Guard,load,dump,sha

def main():
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--out',type=Path,default=D/'rerun')
    out=cli.parse_args().out
    g=Guard(PACK/'simulation/trainer.xml',groups=False)
    for case in ['ff','fb','back','prone']:
        p=out/(case+'.npz')
        xyz=load(p)
        item=g.audit(xyz)
        item.update(stride=1,sha256=sha(p),parts=g.n)
        dump(out/('cad_'+case+'.json'),item)
        print(case,g.n,item['count'],item['clashes'],list(item['hits'])[:5],item['outside_xml'],item['min_ground_mm'],flush=True)
if __name__=='__main__':main()
