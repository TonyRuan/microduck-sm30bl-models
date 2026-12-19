from base import *
g,obj=load()
for n in ['body_L','body_R','rear_tray','trunk','tray_bolts','cargo_and_nuts']:obj[n][1].export('_'+n+'.stl')
