from sweep import *
audit.torch.set_num_threads(1)
policy=audit.PPO.load(audit.POLICY,device='cpu')
tests=[(k,1.2) for k in (.02,.03,.04,.055,.06,.065,.070,.075,.08,.085,.09,.095)]
tests += [(k,r) for r in [.6,.3] for k in (.1,.15,.2,.25,.3,.4)]
records=[]
with (D/'refine.csv').open('w',newline='') as f:
    for k,ref in tests:
        for ratio in (1.,.9,.95):
            row,out=trial(k,ref,policy,ratio)
            if not records:
                writer=csv.DictWriter(f,fieldnames=row)
                writer.writeheader()
            records.append(out)
            writer.writerow(row);f.flush()
            (D/'refine.json').write_text(json.dumps(dict(policy_sha256=audit.digest(audit.POLICY),source_sha256=audit.digest(SRC),tests=records),indent=2)+'\n')
            if row['sec']<20 or row['viol'] or (ratio==1. and abs(row['y'])>.18): break
