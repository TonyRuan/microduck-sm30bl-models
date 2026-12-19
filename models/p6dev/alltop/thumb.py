from pathlib import Path
from PIL import Image,ImageDraw
p=Path('gallery');out=Image.new('RGB',(940,880),'white');d=ImageDraw.Draw(out)
for i,f in enumerate(sorted(p.glob('*1.jpg'))):
 x=i%5*188;y=i//5*146
 out.paste(Image.open(f).resize((186,129)),(x,y));d.text((x+5,y+128),f.stem[:-1],'black')
out.save('thumb.jpg',quality=91)
