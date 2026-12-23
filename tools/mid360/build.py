"""Build the MID360 CUDA module and its wrap-padded float32 direction table."""
import hashlib
from importlib.metadata import version
import json
from pathlib import Path
import struct
import sys
import zlib

import numpy as np
import warp as wp

import kernels

out = Path(sys.argv[1])
out.mkdir(parents=True, exist_ok=True)
pattern = Path(__file__).resolve().parents[2] / "assets/lidar/mid360.npy"
angles = np.load(pattern)
theta, phi = angles[:, 0].astype(np.float32), angles[:, 1].astype(np.float32)
cos_phi = np.cos(phi)
dirs = np.stack((cos_phi * np.cos(theta), cos_phi * np.sin(theta), np.sin(phi)), axis=-1)
with (out / "directions.bin").open("wb") as table:
    table.write(struct.pack("<I", zlib.crc32(pattern.read_bytes())))
    np.concatenate((dirs, dirs[:24000])).tofile(table)

wp.init()
# Fixed entry names let the C++ loader resolve both kernels without parsing CUDA source.
(cubin,) = wp.compile_aot_module(kernels, arch=89, module_dir=out, use_ptx=False, strip_hash=True)
cubin = cubin.replace(out / "lidar.cubin")
manifest = {
    "warp": wp.__version__,
    "mujoco-lidar": version("mujoco-lidar"),
    "numpy": np.__version__,
    "arch": "sm_89",
    "pattern_sha256": hashlib.sha256(pattern.read_bytes()).hexdigest(),
    "cubin_sha256": hashlib.sha256(cubin.read_bytes()).hexdigest(),
}
(out / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n")
