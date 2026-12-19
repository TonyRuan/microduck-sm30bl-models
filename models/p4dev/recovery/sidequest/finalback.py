from beam import *
if __name__=='__main__':
 rows=json.load(open('keep1.json'))
 opts=json.load(open('../opts.json'))
 opts['back']['fold']=[[.02*i,*v]for i,*v in rows[int(sys.argv[1])][0]]
 save(ROOT/'opts.json',opts)
 with Pool(3)as pool:
  for w,q in zip((235,200,250,300),pool.starmap(run,[('back',w,0,0,.002,0,TMAX,.001,.75,.003,9.,ROOT/f'newback{w}.npz',base)for w in (235,200,250,300)])):
   print(w,q['hold_s'],q['stance_last_second'],q['mechanical_limit_over_deg'],q['maximum_abs_rad_s'])
