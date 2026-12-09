# Running the GPU planners on a Jetson Orin

`docs/record/early/results_gpu.json` came from the bundled example, with the `planners:` section below. Each planner runs in its own environment:
- cuRobo v0.7.7 in a venv with NVIDIA's Jetson PyTorch build;
- PyRoki in a venv with JAX 0.6.2 and the PyPI `jax-cuda12-plugin`;
- VAMP from a local build.

```yaml
planners:
  straight-line: {}
  vamp:
    module: panda
    env: {PYTHONPATH: /path/to/vamp/build}          # only if VAMP is not installed in the current environment
  pyroki:
    python: /path/to/pyroki-venv/bin/python
    env:
      PYTHONPATH: /path/to/pyroki_site              # the sm_87 shim, below
      LD_LIBRARY_PATH: /path/to/pyroki-venv/lib/python3.10/site-packages/nvidia/cudnn/lib:/usr/local/cuda/lib64
      XLA_FLAGS: --xla_gpu_autotune_level=0
      XLA_PYTHON_CLIENT_PREALLOCATE: "false"
  curobo:
    python: /path/to/curobo-venv/bin/python
```

**PyRoki needs three Jetson-specific fixes.** The PyPI JAX CUDA plugin ships no sm_87 (Orin) kernels for a few hand-written ops, and JetPack 6.2's cuDNN is older than the plugin requires.
- `pyroki_site/sitecustomize.py` routes LU and the batched triangular solves to JAX's pure-XLA lowerings. It is in [vamp-bench](https://github.com/luaiabuelsamen/vamp-bench/tree/master/bench/pyroki_site).
- cuDNN 9.8 comes from the `nvidia-cudnn-cu12` wheel, installed in the venv only.
- XLA autotuning is off. Its redzone kernel has no sm_87 image; turning it off changes speed, not results.

**Memory.** `XLA_PYTHON_CLIENT_PREALLOCATE=false` matters on a Jetson. Without it, JAX takes about 75% of the unified memory that the CPU shares.

On a desktop GPU with a current JAX, the `pyroki` entry needs only `python:`.
