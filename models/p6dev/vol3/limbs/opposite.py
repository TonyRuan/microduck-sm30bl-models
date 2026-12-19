from verify import *
# Reflect both model and baseline to test the opposite mounting hand.
a=Part(keys[1]);a.old.apply_scale([-1.,1.,1.]);mm=tm.load(D/'cad'/f'{a.name}.stl').apply_scale([-1.,1.,1.])
data=[check(a,mm,h)for h in [.76,.64,.56]]
write(D/'opposite.json',dict(results=data,min_ratio=min(q['min_ratio']for q in data)))
