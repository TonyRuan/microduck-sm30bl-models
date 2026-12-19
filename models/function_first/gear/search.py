from opt import *
for k in ['skin/body_L','trunk','neck_pitch/REF_SM30BL_case','neck_pitch/F02_moving_fork','neck_pitch/fixed_hardware','neck_pitch/F01_fixed_saddle']:
 m=read(k)
 for y1,y2 in [(6,26.8),(26.9,31.2),(31.5,40)]:
  try:v=project(m,y1,y2)
  except:continue
  if v.is_empty:continue
  print(k,y1, [round(x,1) for x in v.bounds])
  if k in ['skin/body_L','trunk']:
   for i in [-15,-10,-5,0,3]:
    a=[Point(dist*0*ang(0)+33.6*ang(np.deg2rad(i+q)))for q in range(-55,18)]
    print(i,'dist',round(min(t.distance(v) for t in a),1),end=';')
   print()
