from contour import *
import hashlib,subprocess,shutil
def sliceone(file):
 root=Path('/tmp/microduck-slicer-cj4j/wasm')
 txt=subprocess.check_output(['node',P/'light/work/slice.mjs',root/'package/dist',root/'defs','frame',file.stem,'flat25',file.parent],text=True)
 y=json.loads(txt)
 file.with_suffix('.slice.json').write_text(txt)
 assert y['sha256']==hashlib.sha256(file.read_bytes()).hexdigest() and y['skips']==[]
 return y['mass']
def sample(folder,level,h=.68,slice=True):
 p=D/folder;cuts=contours(p,level)
 stem=p/('face_%.3f.stl'%level)
 m=publish(cuts,stem)
 pic(cuts,stem.with_suffix('.png'))
 mass=sliceone(stem) if slice else None
 q=score([],h)/score(cuts,h)
 print(folder,level,len(cuts),round(sum(a.area for a in cuts)),mass,q.round(3),round(gap(cuts),2),flush=True)
if __name__=='__main__':
 for l in map(float,sys.argv[2:]):sample(sys.argv[1],l)
