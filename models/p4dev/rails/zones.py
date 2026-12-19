from base import *
for side in (1,-1):
 m=shape(stock('body_L' if side==1 else'body_R'))
 print('Side',side)
 for key,h,n in [('fore_low',[27.858948,side*47.5,202.447952],[1,0,0]),('fore_hi',[27.858948,side*47.5,214.447952],[1,0,0]),('rear',[-57.333333,side*46.888889,211.55556],[0,side,0]),('rear2',[-36.533333,side*46.888889,176.08889],[0,side,0])]:
  print(key)
  for rad in [2.8,3.0,3.25,3.5,4.0,5.0,5.5,6.0,6.5]:
   u=m^pin(rad,np.array(h),np.array(n),.001,25)
   print(rad,round(u.volume(),3),np.round(u.bounding_box(),2)if u.volume()>.001 else'')
