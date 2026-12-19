from render import *
for k in ('lower_bill','body_L'):
 item(D/'cad'/(k+'.stl'),[.35,-.28,-1] if k=='lower_bill' else [1.,.5,1.],'#4ca08e',D/(k+'back.jpg'))
