from coupled import *
d=D/'trials/trunk_110'
m=tm.load(d/'cad.stl');p=tm.load(d/'print.stl')
assert np.max(abs(p.bounds-tm.load('trials/trunk_100/print.stl').bounds))<.0001
a=np.vstack(list(dict(np.load('horn_hit_frames.npz')).values()))
v={'frames':tally(m,'left',pairs=a),'frames_100':tally(base('100'),'left',pairs=a),'frames_P6F':tally(base('F'),'left',pairs=a)}
for side in ['left','right']:
    v[side]=tally(m,side,'horn',.5)
    assert not v[side]['hits']
assert v['frames']['hits']==0
(D/'final_horn.json').write_text(json.dumps(v,indent=2,default=lambda q:q.tolist()))
if (d/'coupled_check.json').is_file():(D/'coupled_check.json').write_bytes((d/'coupled_check.json').read_bytes())
