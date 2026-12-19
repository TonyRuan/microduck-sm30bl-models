"""Build the optional native rollout accelerator against the installed MuJoCo wheel."""
from pathlib import Path
import hashlib
import platform
import tempfile
import shutil
import subprocess

import mujoco

HERE=Path(__file__).resolve().parent

def target_file():
    library=Path(mujoco.__file__).resolve().parent
    identity=(str(library)+mujoco.__version__+platform.machine()).encode()
    fingerprint=hashlib.sha256(identity+(HERE/'oscillator.cc').read_bytes()).hexdigest()[:20]
    suffix='.dylib' if platform.system()=='Darwin' else '.so'
    return Path(tempfile.gettempdir())/'microduck-rollouts'/f'{fingerprint}{suffix}'

def build():
    root=Path(mujoco.__file__).resolve().parent
    target=target_file()
    target.parent.mkdir(exist_ok=True,parents=True)
    system=platform.system()
    cc=shutil.which('clang++') or shutil.which('g++')
    if not cc:
        raise RuntimeError('Install a C++17 compiler to rebuild the trajectory-search accelerator.')
    if system=='Darwin':
        lib=next(root.glob('libmujoco.*.dylib'))
        deps=subprocess.check_output(['otool','-D',str(lib)],text=True)
        original=deps.splitlines()[1].strip()
        subprocess.run([cc,'-std=c++17','-O3','-dynamiclib','-I'+str(root/'include'),str(HERE/'oscillator.cc'),str(lib),'-o',str(target)],check=True)
        if original!=str(lib):
            subprocess.run(['install_name_tool','-change',original,str(lib),str(target)],check=True)
    elif system=='Linux':
        lib=next(root.glob('libmujoco.so.*'))
        subprocess.run([cc,'-std=c++17','-O3','-fPIC','-shared','-I'+str(root/'include'),str(HERE/'oscillator.cc'),str(lib),'-Wl,-rpath,'+str(root),'-o',str(target)],check=True)
    else:
        raise RuntimeError('Native parameter search currently supports macOS or Linux. The walking policy runs in plain Python.')
    return target

if __name__=='__main__':
    print(build())
