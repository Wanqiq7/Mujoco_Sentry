"""Optional native arithmetic for four contacts; scalar Python remains fallback."""
import ctypes
from functools import lru_cache
import hashlib
from pathlib import Path
import shutil
import subprocess
import tempfile
import warnings

import numpy as np


@lru_cache(maxsize=1)
def load_kernel():
    source = Path(__file__).with_suffix('.cpp')
    compiler = shutil.which('c++')
    if compiler is None:
        warnings.warn('No C++ compiler: using slower Python contact solver', RuntimeWarning)
        return None
    cache = source.parent / '.cache' / 'contact'
    library = cache / (hashlib.sha256(source.read_bytes()).hexdigest()[:16]+'.so')
    try:
        cache.mkdir(parents=True, exist_ok=True)
        if not library.exists():
            with tempfile.TemporaryDirectory(dir=cache) as folder:
                output = Path(folder)/'contact.so'
                subprocess.run([compiler, '-O3', '-std=c++17', '-shared', '-fPIC',
                                str(source), '-o', str(output)], check=True, capture_output=True, timeout=30)
                output.replace(library)
        lib = ctypes.CDLL(str(library))
    except (OSError, subprocess.SubprocessError) as error:
        warnings.warn(f'Native contact unavailable; using Python solver: {type(error).__name__}', RuntimeWarning)
        return None
    double = np.ctypeslib.ndpointer(dtype=np.float64, flags='C_CONTIGUOUS')
    integer = np.ctypeslib.ndpointer(dtype=np.int32, flags='C_CONTIGUOUS')
    lib.contact_forces.argtypes = [double]*6+[integer, integer, ctypes.c_int, double, double]
    lib.contact_forces.restype = None
    return lib.contact_forces
