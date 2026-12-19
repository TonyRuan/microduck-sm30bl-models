from model import *
out=D/'print_sources/STL/skin';out.mkdir(exist_ok=True,parents=True)
for side in 'LR':
    a,b,c=design(side);r=to_mesh(b)
    ref=A/f'fit_42/revisions/head_{side}.json'
    q=np.array(json.loads(ref.read_text())['local_to_print'])
    target=out/f'head_{side}_trial.stl'
    r.apply_transform(q).export(target)
    rebuilt=tr.load_mesh(target)
    assert rebuilt.is_volume and rebuilt.body_count==1 and rebuilt.euler_number==original(side).euler_number
    base=A/f'fit_42/print/STL/skin/head_{side}.stl'
    assert np.max(abs(tr.load_mesh(base).bounds-rebuilt.bounds))<.0003
    print(side,rebuilt.volume,rebuilt.bounds,rebuilt.is_volume)
