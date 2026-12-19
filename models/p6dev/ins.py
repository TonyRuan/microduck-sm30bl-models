p='P6/evaluate.py'
s=open(p).read().replace("name=args['case'];m=model","name=args['case'];seat=args.get('seat',False)\n if seat:\n  from probe.seat import apparatus,support,indexes\n  m=apparatus(args);bounds=load().jnt_range.copy()\n else:m=model").replace(' cap=LIMIT*args',' if not seat:bounds=m.jnt_range\n cap=LIMIT*args').replace('limit(m,d,cap);mj.mj_step(m,d)','limit(m,d,cap)\n   if seat:stops[t,indexes]=support(args,d)\n   mj.mj_step(m,d)').replace('m.jnt_range[1:,0]-X,X-m.jnt_range[1:,1]','bounds[1:,0]-X,X-bounds[1:,1]')
open(p,'w').write(s)
