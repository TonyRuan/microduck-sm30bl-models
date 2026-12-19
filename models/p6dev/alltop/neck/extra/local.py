from review import *
import inspect
from sweep import run_checks
tag=sys.argv[1]
source=inspect.getsource(run_checks)
source=source.replace("D/f'print/{k}.stl'","E/f'{tag}.stl'").replace("np.array(read(D/'summary.json')[k]['print_to_assembly'])","pose(k)").replace("D/'sweep.json'","E/f'v{tag}/sweep.json'")
exec(source,globals())
run_checks()
