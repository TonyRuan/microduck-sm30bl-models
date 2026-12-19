"""Regenerate missing or stale slice records in parallel. No machine G-code is retained."""
import argparse
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import subprocess
import hashlib
import json
import os

HERE=Path(__file__).resolve().parent
OUT=HERE.parent

def load(path): return json.loads(path.read_text())

def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('engine',type=Path)
    ap.add_argument('definitions',type=Path)
    ap.add_argument('--workers',type=int,default=4)
    args=ap.parse_args()
    jobs=[];records={}
    for group in ('frame','joint','skin','tray','thigh','fit'):
        folder=OUT/'STL'/group if group!='fit' else OUT/'fit'
        path=HERE/(group+'_slices.json')
        if not path.exists():
            subprocess.run(['node',str(HERE/'slice.mjs'),str(args.engine),str(args.definitions),group],check=True)
        docs=load(path);records[group]=docs
        for item in docs['parts']:
            mesh=folder/(item['name']+'.stl')
            if hashlib.sha256(mesh.read_bytes()).hexdigest()!=item['sha256']:
                jobs.append((group,item,mesh))
    def run(job):
        group,item,mesh=job
        command=['node',str(HERE/'slice.mjs'),str(args.engine),str(args.definitions),group,item['name']]
        result=subprocess.run(command,capture_output=True,text=True)
        if result.returncode:raise RuntimeError(result.stderr[-1000:])
        row=json.loads(result.stdout)
        assert row['sha256']==hashlib.sha256(mesh.read_bytes()).hexdigest(),mesh
        print(group,row['name'],round(row['mass'],4),flush=True)
        item.update(row)
    with ThreadPoolExecutor(args.workers) as pool:list(pool.map(run,jobs))
    for group,data in records.items():
        target=HERE/(group+'_slices.json')
        target.write_text(json.dumps(data,indent=2)+'\n')
    print('re-sliced',len(jobs),'changed files')

if __name__=='__main__':main()
