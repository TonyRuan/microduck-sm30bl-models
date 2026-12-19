"""Equal-volume FDM coupons with identical 60 × 60 × 30 mm envelopes."""
from pathlib import Path
from hashlib import sha256
from math import pi, cos, sin, hypot
from struct import pack, unpack
import json, subprocess, sys, tempfile

HERE = Path(__file__).resolve().parent
CUT = HERE.parents[1] / 'face' / 'cut.mjs'
WASM = Path('/tmp/microduck-slicer-cj4j/wasm')
ENGINE, DEFS = [Path(v).resolve() for v in sys.argv[1:]] if sys.argv[1:] else (WASM / 'package/dist', WASM / 'defs')
R, H, N, A = 30., 30., 2048, 1.8
DENSITY = 1.27

def ring(k, amp):
    # Both profiles have the same continuous cross-sectional area, since the
    # averages of cos(k*t) and cos(k*t)^2 are zero and 1/2 respectively.
    vs = []
    for i in range(N):
        t = 2*pi*i/N
        r = R - amp*(1-cos(k*t))
        vs.append(unpack('<ff', pack('<ff',r*cos(t),r*sin(t))))
    return vs

def edges(vs):
    return zip(vs, vs[1:] + vs[:1])

def area(vs):
    return sum(x*v-y*u for (x,y),(u,v) in edges(vs))/2

def stl(vs):
    # Triangulated caps and sides with consistent outward winding.
    data = bytearray(80) + pack('<I', 4*N)
    for (x,y),(u,v) in edges(vs):
        a,b,c,d = (x,y,0),(u,v,0),(u,v,H),(x,y,H)
        l = hypot(u-x,v-y)
        normal = ((v-y)/l, (x-u)/l, 0)
        for n,p,q,r in [((0,0,-1),(0,0,0),b,a),((0,0,1),(0,0,H),d,c),(normal,a,b,c),(normal,a,c,d)]:
            data.extend(pack('<12fH',*n,*p,*q,*r,0))
    return data

def measure(k, target):
    # Compensate for the finite tessellation of the two continuous shapes.
    lo, hi = A-0.01, A+0.01
    for _ in range(25):
        amp = (lo+hi)/2
        vs = ring(k,amp)
        if area(vs)>target: lo=amp
        else: hi=amp
    s = area(vs)
    assert abs(s-target)<1e-4
    assert all(min(w)==-R and max(w)==R for w in zip(*vs))
    per = sum(hypot(x-u,y-v) for (x,y),(u,v) in edges(vs))
    b = stl(vs)
    with tempfile.TemporaryDirectory(dir=HERE) as tmp:
        # Temporary filename selects the exact existing support-free profile.
        temp = Path(tmp)
        (temp/'face_one.stl').write_bytes(b)
        (temp/'cut.mjs').write_bytes(CUT.read_bytes())
        raw = json.loads(subprocess.check_output(['node', temp/'cut.mjs', ENGINE, DEFS, 'skin','face_one','grid25']))
    assert raw.pop('name')=='face_one'
    assert raw['sha256']==sha256(b).hexdigest() and raw['layers']==round(H/.2)
    assert not raw['support_paths'] and raw['adhesion']=='none'
    grams = {t:mm*pi*(raw['settings']['material_diameter']/2)**2*DENSITY/1000 for t,mm in raw['lengths'].items()}
    assert abs(sum(grams.values())-raw['mass'])<1e-8
    return dict(k=k, amplitude_mm=amp, envelope_mm=[2*R,2*R,H], volume_cm3=s*H/1000,
                perimeter_mm=per, external_area_cm2=(2*s+H*per)/100,
                mass_g=raw['mass'], wall_g=grams['WALL-INNER']+grams['WALL-OUTER'],
                path_mass_g=grams, effective_density_g_cm3=raw['mass']/(s*H/1000), slicing=raw)

if __name__ == '__main__':
    target = area(ring(4,A))
    smooth,wavy = [measure(k,target) for k in (4,16)]
    assert smooth['slicing']['settings']==wavy['slicing']['settings']
    output = dict(coupon_only=True, PETG_g_cm3=DENSITY, smooth=smooth, wavy=wavy, 
                  savings_pct={key:100*(1-smooth[key]/wavy[key]) for key in 
                               ['external_area_cm2','perimeter_mm','wall_g','mass_g','effective_density_g_cm3']})
    (HERE/'results.json').write_text(json.dumps(output,indent=2)+'\n')
    for row in [smooth,wavy]: del row['slicing']
    print(json.dumps(output,indent=2))
