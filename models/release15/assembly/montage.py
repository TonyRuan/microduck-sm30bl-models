from PIL import Image,ImageDraw
from pathlib import Path
A=Image.new('RGB',(1215,1296),'white');d=ImageDraw.Draw(A)
for i,f in enumerate(sorted(Path('guide').glob('step_*.png'))):
 im=Image.open(f).crop((0,0,824,640)).resize((207,161));x=243*(i%5);y=162*(i//5);A.paste(im,(x,y));d.text((x+212,y),f.stem[5:],fill='black')
A.save('montage.png')
